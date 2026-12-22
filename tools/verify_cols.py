#!/usr/bin/env python3
# verify_cols.py - 逐列比对两份固件日志（12 或 13 列均可）：按 n 对齐，输出每列最大绝对误差
import sys

NAMES = ['n', 't', 'x', 'y', 's', 'c', 'r', 'd', 'th1', 'th2', 'th3', 'psi', 't_us']
EXACT = {1, 2, 3, 4, 5, 6, 7, 8, 11}      # t,x,y,s,c,r,d,th1,psi 要求逐位一致
TOL = {9: 1.0e-4, 10: 1.0e-4}             # th2/th3 受 4 位小数打印量化限制

def load(path):
    rows = {}
    with open(path) as f:
        for line in f:
            p = line.strip().split(',')
            if len(p) < 12:
                continue
            try:
                n = int(p[0]); vals = [float(x) for x in p[1:]]
            except ValueError:
                continue
            rows[n] = vals
    return rows

def main():
    a = load(sys.argv[1]); b = load(sys.argv[2])
    common = sorted(set(a) & set(b))
    if not common:
        print('FAIL: 没有可比对的公共 n'); return 1
    cols = min(min(len(v) for v in a.values()), min(len(v) for v in b.values()))
    worst = [0.0] * cols
    bad = [0] * cols
    for n in common:
        for i in range(cols):
            d = abs(a[n][i] - b[n][i])
            if d > worst[i]: worst[i] = d
            if d > TOL.get(i + 1, 1.0e-6): bad[i] += 1
    print('rows=%d cols=%d' % (len(common), cols + 1))
    for i in range(cols):
        print('  %-4s max=%.3e  over=%d' % (NAMES[i + 1], worst[i], bad[i]))
    ok = all(b == 0 for b in bad)
    print('PASS' if ok else 'FAIL')
    return 0 if ok else 1

if __name__ == '__main__':
    sys.exit(main())
