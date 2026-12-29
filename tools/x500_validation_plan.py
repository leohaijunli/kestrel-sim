"""Generate the planned X500 paired trials. Does not connect to any vehicle."""
from pathlib import Path
import csv
import random
import sys

# K = Kestrel, G = Gazebo. Seeds identify external disturbance traces,
# not equivalent native RNG streams. This matrix contains no measured results.
cases = [
    ("M0", "无风基准", "Box60，原始载荷，固定 PX4 参数", 30),
    ("M1", "侧风", "Box60，起飞前开始恒定向东 5 m/s", 30),
    ("M2", "阵风", "Box60，矩形首边开始后 5 s 施加向东 8 m/s 梯形阵风，升降各 1 s、保持 3 s", 30),
    ("M3", "对称载荷", "Box60，机体质心加 0.2 kg 立方体，边长 0.1 m，重算惯量", 30),
    ("M4", "偏心载荷", "同 M3，载荷中心沿 FRD 正 X 偏移 0.1 m，重算质心及完整惯量", 30),
    ("P1", "长稳态", "无风，60 m 悬停 30 min 后返航，独立冷启动", 3),
]
def generate(path):
    rng = random.Random(604250)
    rows = []
    for code, name, spec, n in cases:
        order = ["KG","GK"]*(n//2) + (["KG"] if n%2 else [])
        rng.shuffle(order)
        for i, sequence in enumerate(order):
            rows.append([code, name, spec, i+1, 250000+i, sequence, "待执行"])
    rng.shuffle(rows)
    with Path(path).open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["顺序","工况","名称","条件","配对编号","外部扰动序列ID","组内顺序 K为Kestrel G为Gazebo","状态"])
        w.writerows([[i+1]+r for i,r in enumerate(rows)])
if __name__ == "__main__":
    generate(sys.argv[1])
