import time
import threading
from gpiozero import LED
import argparse

def parse_args(argv=None):
    """コマンドライン引数を読み取る。--pin-mode 2x2 / 2x3（既定は 2x3）"""
    parser = argparse.ArgumentParser(description="点字ピン方向定位デバイス（2x2 / 2x3 ピンモード切替）")
    parser.add_argument("mode", choices=["1","2","3","4","5","6","mae","back4","back6","hidari4","migi4","blink"], default="1",
                        help="実行するもの: 上げるピン番号 or 上げるパターン or 一連のテスト")
    parser.add_argument("--delay", default="3",
                            help="実行するもの: 上げるピン番号 or 上げるパターン or 一連のテスト")
    return parser.parse_args(argv)

# SDA:pin2  SCL:pin3  TXD:pin14  RXD:pin15
GPIOS=[23,24,25,8,7,1,12,16,20]
DELAY=3

_pins = [LED(g, initial_value=False) for g in GPIOS]

def show(elevs,delay):
    for i in elevs:
        _pins[i-1].on()
    time.sleep(delay)
    for j in elevs:
        _pins[j-1].off()


"""
def first():
    for count in range(2):
        list=[0,1,2,3,4,5]
        for block in range(6):
            if (block==0) and (count!=0):
                ex=r
                r=random.randint(0,len(list)-1)
                while ex==r:
                    r=random.randint(0,len(list)-1)
            else:
                r=random.randint(0,len(list)-1)
            print(r)
            list.pop(r)
            show(r,3)
"""

if __name__=="__main__":
    args=parse_args()
    DELAY=int(args.delay)
    if args.mode=="1" or args.mode=="2" or args.mode=="3" or args.mode=="4" or args.mode=="5" or args.mode=="6":
        show([int(args.mode)],DELAY)
    elif args.mode=="mae":
        show([1,4],DELAY)
    elif args.mode=="back6":
        show([3,6],DELAY)
    elif args.mode=="back4":
        show([2,5],DELAY)
    elif args.mode=="hidari4":
        show([1,2],DELAY)
    elif args.mode=="migi4":
        show([4,5],DELAY)
    elif args.mode=="blink":
        show([1,4],DELAY)
        show([],DELAY)
        show([1,4],DELAY)
        show([],DELAY)
        show([1,4],DELAY)