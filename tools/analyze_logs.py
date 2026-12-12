# Ringkas gateway-com6.log dan node-com*.log menjadi statistik per node.
import re, sys, collections, statistics as st
gw = open('gateway-com6.log', encoding='utf-8', errors='replace').read().splitlines()
start = sys.argv[1] if len(sys.argv) > 1 else '00:00:00'   # abaikan baris sebelum jam ini (HH:MM:SS)

rx = collections.defaultdict(list)       # node -> [(t, seq, T, H, status, rssi)]
for l in gw:
    if l[:8] < start: continue
    m = re.search(r'\[RX\] node=(\d) seq=(\d+) T=([\d.\-nan]+) H=([\d.\-nan]+) status=0x(\w+) rssi=(\S+)', l)
    if m: rx[int(m[1])].append((l[:8], int(m[2]), m[3], m[4], int(m[5], 16), m[6]))
print('=== Gateway RX (sejak %s) ===' % start)
for n in sorted(rx):
    r = rx[n]; seqs = [x[1] for x in r]
    lost = 0; resets = 0; dup = 0
    for a, b in zip(seqs, seqs[1:]):
        d = (b - a) & 0xFFFF
        if d == 0: dup += 1
        elif d == 1: pass
        elif d < 1000: lost += d - 1
        else: resets += 1
    rs = [int(x[5]) for x in r if x[5] not in ('n/a',)]
    faults = sum(1 for x in r if not x[4] & 1)
    tot = len(r) + lost
    print(f'N{n}: rx={len(r)} lost={lost} ({100*lost/tot if tot else 0:.1f}%) dup={dup} seq_reset={resets} fault_pkt={faults} '
          f'rssi min/avg/max={min(rs) if rs else "-"}/{st.mean(rs) if rs else 0:.0f}/{max(rs) if rs else "-"}')

print('\n=== Event gateway ===')
for k in ('[ALARM]', '[WIFI]', '[PORTAL]', '[RADIO]', '[BLYNK] connected', 'DIBUANG', 'PROBE'):
    c = [l for l in gw if k in l and l[:8] >= start]
    print(f'{k}: {len(c)}' + (('  terakhir: ' + c[-1][:200]) if c else ''))

import glob
print('\n=== Node ===')
for f in sorted(glob.glob('node-com*.log')):
    L = [l for l in open(f, encoding='utf-8', errors='replace').read().splitlines() if l[:8] >= start]
    ok = sum('ACK_OK' in l for l in L); fail = sum('GAGAL' in l and 'SEND_CB' in l for l in L)
    tx = sum('[TX]' in l for l in L)
    flt = [l for l in L if '[AHT] FAULT' in l]
    rec = sum('recovery' in l.lower() for l in L)
    hunts = [l for l in L if '[HUNT]' in l and 'scan' not in l]
    print(f'{f}: TX={tx} ACK_OK={ok} ACK_GAGAL={fail} ({100*fail/(ok+fail) if ok+fail else 0:.1f}%) AHT_fault={len(flt)} i2c_recovery_lines={rec} hunt_hasil={len(hunts)}')
    for h in hunts[-2:]: print('   ', h[:220])
    for h in flt[-2:]: print('   ', h[:220])
