import os,time
import requests
import polyline
import argparse
import folium
import datetime
import numpy as np
from pyproj import Transformer
from turn_map import extract_corners
from vincenty import vincenty_inverse

from solenoid import Display
from decideSolenoids import whichSolenoid
from GNSS import GNSSReader
from userDirection import HeadingReader


DESTINATION = [35.889385,139.969747]
current = [35.889463,139.970546]
SNAP_RADIUS_M=50
TIMEOUT_SEC = 10
COSTING = "pedestrian"
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
MAP_DIR = os.path.join(BASE_DIR, "../Maps", "routes")
LOG_DIR = os.path.join(BASE_DIR, "..", "logs")
LOG = os.path.join(LOG_DIR, "log.txt")
ROUTES_LOG = os.path.join(LOG_DIR, "routes.txt")
COORDS_LOG = os.path.join(LOG_DIR, "coords.txt")

VALHALLA_ROUTE_URL = "http://localhost:8002/route"
CARTO_KEY = "cb1_44j7_1_420580e3a4f5727c0fe3bb6e"
MAP_TILE="voyager"
EPSG_M = "EPSG:6677"
REROUTE_THRESHOLD_M = 20
POLL_INTERVAL_SEC = 1.0
_to_m = Transformer.from_crs("EPSG:4326", EPSG_M, always_xy=True)
def parse_args(argv=None):
    """コマンドライン引数を読み取る。pin-mode 2x2 / 2x3（既定は 2x3）"""
    parser = argparse.ArgumentParser(description="点字ピン方向定位デバイス（2x2 / 2x3 ピンモード切替）")
    parser.add_argument("mode", choices=["solid", "blink"],
                        help="ソレノイドの並び:")
    return parser.parse_args(argv)


def logger(filePath, content, mode="indentionW"):
    print(content)
    dt_now = datetime.datetime.now()
    t = dt_now.strftime('[%Y-%m-%d %H:%M:%S]    ')
    if filePath == COORDS_LOG:
        t = dt_now.strftime('[%H:%M:%S, ')
    sep = "\n"
    if mode == "indention":
        sep = "   "
    elif mode == "init":
        t, sep = "\n\n=========================\n", "\n"
    elif mode == "end":
        t, sep = "\n", "\n=========================\n\n"
    with open(filePath, "a", encoding="utf-8") as f:     # 文字コードを明示 (環境のロケールに依存しない)
        print(f"{t}{content}{sep}", file=f)
def cumulative_route_distance(coords):
    """
    route上の各点までの累積距離[m]
    """
    acc = [0.0]
    for i in range(len(coords) - 1):
        acc.append(acc[-1] + vincenty_inverse(coords[i], coords[i + 1])["distance"])

    return acc
def check_route_shape(cur, coords, leg_length_m):
    """Valhallaが返した形が「使える経路」か、3つの条件で確かめる。"""
    if leg_length_m <= 0:
        return False, "legの長さが0"
    if len(coords) < 2:
        return False, "形の点が2点未満"
    if coords[0] == coords[-1]:
        return False, "形の始点と終点が同じ点"
    v = vincenty_inverse(cur, coords[0])
    if v is None or v["distance"] > SNAP_RADIUS_M:
        return False, "形の始点が現在地から50mより遠い"
    return True, ""
def latlon_to_xy(latlon):
    """(緯度, 経度) のリスト → メートル座標の (N,2) 配列"""
    lat = np.array([p[0] for p in latlon])
    lon = np.array([p[1] for p in latlon])
    x, y = _to_m.transform(lon, lat)
    return np.column_stack([x, y])
def find_edge(coords, current, max_dist=REROUTE_THRESHOLD_M):
    """最傍エッジの番号と、その距離[m]を返す"""
    P = latlon_to_xy(coords)
    p = latlon_to_xy([current])[0]
    A, B = P[:-1], P[1:]
    AB = B - A
    L2 = (AB ** 2).sum(axis=1)
    t = ((p - A) * AB).sum(axis=1) / np.where(L2 > 0, L2, 1.0)
    t = np.clip(t, 0.0, 1.0)
    d = np.linalg.norm(A + t[:, None] * AB - p, axis=1)
    i = int(np.argmin(d))
    return (i if d[i] <= max_dist else None), float(d[i])
def plotElevSolenoids(sole_set, mode,pinN):
    marks = ["①", "②", "③", "④", "⑤", "⑥"]
    if mode=="solid":
        for i in sole_set:
            marks[i - 1] = "●"
    elif mode.startswith("blink"):
        for i in sole_set:
            marks[i - 1] = "○"
    a, b, c, d, e, f = marks
    if pinN==6:
        elevSoles=f"\n[{a}] [{d}]\n[{b}] [{e}]\n[{c}] [{f}]"
    elif pinN==4:
        elevSoles=f"\n[{a}] [{d}]\n[{b}] [{e}]"
    return elevSoles
"""
def show_direction(solenoid,edge_direction, mode, heading,pinN):
    sole_set = whichSolenoid((edge_direction - heading) % 360, pinN)
    solenoid.set(sole_set, mode)
    elevSoles=plotElevSolenoids(sole_set, mode,pinN)
    return sole_set,elevSoles
"""
def fetch_route(cur, dest, save_map=True):
    body = {
        "locations": [
            {"lat": cur[0], "lon": cur[1],"radius": SNAP_RADIUS_M},
            {"lat": dest[0], "lon": dest[1],"radius": SNAP_RADIUS_M},
        ],
        "costing": COSTING,
        "costing_options": {"pedestrian": {"sidewalk_factor":0.5,"walkway_factor":0.5,"alley_factor": 3.0, "driveway_factor": 25.0}},
        "id": "reroute_demo",
    }
    resp = requests.post(VALHALLA_ROUTE_URL, json=body, timeout=TIMEOUT_SEC)
    resp.raise_for_status()
    leg = resp.json()["trip"]["legs"][0]
    coords = polyline.decode(leg["shape"], precision=6)
    ok, reason = check_route_shape(cur, coords, leg.get("summary", {}).get("length", 0))
    if not ok:
        print("valhalla:不正経路を取得")
        raise ValueError(f"Valhallaの経路が使えない: {reason}")

    print(coords)

    lats = [c[0] for c in coords]
    lons = [c[1] for c in coords]
    distances = cumulative_route_distance(coords)

    if save_map:
        m = folium.Map(
            location=[(lats[0] + lats[-1]) / 2, (lons[0] + lons[-1]) / 2],
            zoom_start=18,
            tiles=f"https://{{s}}.basemaps.cartocdn.com/rastertiles/{MAP_TILE}/{{z}}/{{x}}/{{y}}{{r}}.png?key={CARTO_KEY}",
            attr='&copy; OpenStreetMap contributors &copy; CARTO',
            max_zoom=20,
        )
        folium.PolyLine(coords, color="red", weight=4, opacity=0.9).add_to(m)
        folium.Marker([lats[0], lons[0]], popup="現在地", icon=folium.Icon(color="blue")).add_to(m)
        folium.Marker([lats[-1], lons[-1]], popup="目的地", icon=folium.Icon(color="green")).add_to(m)
        os.makedirs(MAP_DIR, exist_ok=True)         # フォルダが無いと保存に失敗し、経路取得を延々やり直してしまう
        dt_now = datetime.datetime.now()
        t = dt_now.strftime('%m%d_%H%M')
        m.save(os.path.join(MAP_DIR, f"{t}route_map.html"))

    corners = extract_corners(coords,distances,save_map)
    return {"coords": coords,
            "distances": distances,
            "corners": corners}
def show_direction(solenoid,edge_direction, mode, heading):
    sole_set = whichSolenoid((edge_direction - heading) % 360, 6)
    solenoid.set(sole_set, mode)
    elevSoles=plotElevSolenoids(sole_set, mode,6)
    return sole_set,elevSoles

def main(solenoid,M): #core
    destination=DESTINATION
    solenoid.set(set(), "solid")
    """
    dest = wait_for_destination(DESTINATION_FILE, poll_sec=2.0, log=lambda m: logger(LOG, m))
    destination = [dest["lat"], dest["lon"]]
    logger(LOG, f"目的地: {dest['name']} lat={dest['lat']} lon={dest['lon']}")

    """
    #head = HeadingReader()
    head =HeadingReader()
    route = None
    mode=M
    while True:
        t0 = time.monotonic()
        pos = current
        if route is None:
            print(f"current:{pos},目的地:{destination}")
            try:
                route = fetch_route(pos, destination,True)
            except Exception as e:
                route = None
                time.sleep(2)
                continue
        curIndex, distance = find_edge(route["coords"], pos)
        if curIndex is None:
            solenoid.set(set(),"solid")
        # --- メイン処理 ---
        edge_bearing = vincenty_inverse(pos,route["coords"][curIndex + 1])["azimuth1"]  # 目標は「次の頂点」(curIndex は今いるエッジの始点=後ろの頂点)  #route["bearings"][curIndex] if curIndex is not None else None
        # 目標方位は「経路上の少し先の点 (lookahead)」への方位にする。
        # 経路から横にずれていれば方位が経路側へ傾き、歩くほど経路へ戻る。
        # 目標点が定まらない場合だけ、従来のエッジ方位にフォールバックする。
        guide_bearing = edge_bearing

        
        hd = head.get()
        if hd is None:
            solenoid.set(set(),"solid")
        else:
            heading, mag_cal = hd
            sets,elevs = show_direction(solenoid,guide_bearing,mode,heading)
        """
            warn = f"警告: 磁気校正が不足 (mag={mag_cal}) " if mag_cal < 2 else ""
            logger(LOG, f"{warn}現在地: {pos[0]:.6f},{pos[1]:.6f} (edge={curIndex}) 距離: {distance:.1f}m "
                        f"相対角:{(guide_bearing - heading)%360:.1f} 磁気校正値:{mag_cal} {elevs}")
            guide_bearing = guide_bearing if guide_bearing is not None else float("nan")
            logger(COORDS_LOG, f"{pos[0]},{pos[1]},{(guide_bearing - heading)%360:.1f}, {heading:.1f}, {guide_bearing:.1f}],", "indention")
        """
        time.sleep(max(0.0, POLL_INTERVAL_SEC - (time.monotonic() - t0)))
        logger(LOG, f"現在地: {pos[0]:.6f},{pos[1]:.6f} (edge={curIndex}) 距離: {distance:.1f}m "
                                f"相対角:{(guide_bearing - heading)%360:.1f} 磁気校正値:{mag_cal} {elevs}")
        logger(COORDS_LOG, f"{pos[0]},{pos[1]},{(guide_bearing - heading)%360:.1f}, {heading:.1f}, {guide_bearing:.1f}],", "indention")


if __name__=="__main__":
    solenoid = Display()
    args=parse_args()
    main(solenoid,args.mode)

