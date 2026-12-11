#!/usr/bin/env python3
# Compares the steps two Klipper hosts gave the same board over a whole run
# (a print): Klipper's (a scribbler capture's messages.txt) and microklippy's
# (--log). Each stepper's steps are rebuilt from queue_step,
# set_next_step_dir and reset_step_clock as the board runs them. The run is
# cut into blocks of motion at the pauses (no step on any stepper for
# --gap seconds: heating, homing's waits); each block's steps are aligned on
# its first step, since when a block starts depends on when each host got
# there. Then per stepper: the number of steps (whole run and each block),
# the directions, and the step times (largest difference and 99.9th
# percentile, microseconds), and where the two first part if they do.
#
# usage: compare_steps.py KLIPPER_MESSAGES MICROKLIPPY_LOG [--raw MKL_RAW_STEPS] [--after-homing] [--freq HZ] [--gap S] [--limit-us US]
#
# The limit is 50 us by default: each host's step compression may place a step up to
# max_stepper_error (25 us) from its true time, so two hosts with the same true times may differ by
# twice that in what the board runs.
#
# This file is part of microklippy and may be distributed under the terms
# of the GNU GPLv3 license.
import re, sys

LINE = re.compile(r'^\s*([\d.]+)\s+(\S+)\s+(->|<-)\s+(?:seq=[0-9a-f]+\s+)?(.*)$')


SEQ = re.compile(r'->\s+seq=([0-9a-f]+)\s')


def parse(path):
    """The messages, without those of retransmitted blocks (a sequence number that goes back: the
    board runs each block once)."""
    events = []
    next_seq, last_block = None, None
    for line in open(path):
        m = LINE.match(line)
        if not m:
            continue
        t, chip, d, rest = m.groups()
        sm = SEQ.search(line)
        if d == '->' and sm and not rest.startswith('('):
            seq = int(sm.group(1), 16)
            if (seq, t) == last_block:
                pass        # (more messages of the same block: they share its time)
            elif next_seq is not None and not rest.startswith('identify') and seq != next_seq:
                continue    # a block sent again (a new one always has the next number)
            else:
                next_seq = (seq + 1) & 15
            last_block = (seq, t)
        if rest.startswith('('):
            continue
        parts = rest.split()
        params = {}
        for p in parts[1:]:
            k, _, v = p.partition('=')
            try:
                params[k] = int(v)
            except ValueError:
                params[k] = v
        events.append((float(t), d, parts[0], params))
    start = 0
    for i, e in enumerate(events):
        if e[1] == '->' and e[2] == 'identify' and e[3].get('offset') == 0:
            start = i
    return events[start:]


def steps(events):
    """{oid: [(clock, dir)]} as the board ran them, and the steppers' oids from config_stepper.

    A homing move's steps after its trigger are dropped as the board drops them: the position
    the board reports afterwards (stepper_position) says how many were not taken. After
    reset_step_clock the next interval counts from that clock (from 0: an absolute clock,
    extended to 64 bits by the latest clock answer)."""
    out, last, sdir, nxt, pos = {}, {}, {}, {}, {}
    oids = []
    homed = {}   # oid: how many of its steps came before its last homing ended
    hi = 0       # the board clock's upper bits, from the clock answers
    last_lo = None
    for t, d, name, p in events:
        if d == '<-' and name == 'clock':
            c = p['clock']
            if last_lo is not None and c < last_lo:
                hi += 1 << 32
            last_lo = c
            continue
        if d == '<-' and name == 'stepper_position':
            o = p['oid']
            extra = pos.get(o, 0) - p['pos']
            lst = out.get(o, [])
            while extra and lst:
                c, dd = lst.pop()
                extra -= 1 if dd else -1
            pos[o] = p['pos']
            homed[o] = len(lst)
            continue
        if d != '->':
            continue
        if name == 'config_stepper':
            oids.append(p['oid'])
        elif name == 'reset_step_clock':
            last[p['oid']] = ('abs', p['clock'])
        elif name == 'set_next_step_dir':
            nxt[p['oid']] = p['dir']
        elif name == 'queue_step':
            o = p['oid']
            if o in nxt:
                sdir[o] = nxt.pop(o)
            c, iv = last.get(o, ('abs', 0)), p['interval']
            lst = out.setdefault(o, [])
            if isinstance(c, tuple):
                # the first step after a reset: a 32-bit clock, extended near the board's clock now
                lo = (c[1] + iv) & 0xffffffff
                ref = hi + (last_lo or 0)
                c64 = (ref & ~0xffffffff) + lo
                if c64 < ref - (1 << 31):
                    c64 += 1 << 32
                elif c64 > ref + (1 << 31):
                    c64 -= 1 << 32
                c = c64 - iv
            dd = sdir.get(o, 0)
            for _ in range(p['count']):
                c += iv
                lst.append((c, dd))
                iv += p['add']
            pos[o] = pos.get(o, 0) + (p['count'] if dd else -p['count'])
            last[o] = c
    steps.homed = homed
    if not oids:
        # a capture started after the configuration: the steppers that stepped
        oids = sorted(out)
    return out, oids


def raw_steps(path):
    raw_steps.homed = {}
    """microklippy's own record (MKL_RAW_STEPS): its steps before compression, with the positions
    the board reported after each homing (the steps past a trigger dropped as the board drops them)."""
    out, pos = {}, {}
    for line in open(path):
        w = line.split()
        if not w:
            continue
        if w[0] == 's':
            o, c, d = int(w[1]), int(w[2]), int(w[3])
            out.setdefault(o, []).append((c, d))
            pos[o] = pos.get(o, 0) + (1 if d else -1)
        elif w[0] == 'p':
            o, p = int(w[1]), int(w[2])
            extra = pos.get(o, 0) - p
            lst = out.get(o, [])
            while extra and lst:
                c, d = lst.pop()
                extra -= 1 if d else -1
            pos[o] = p
            raw_steps.homed[o] = len(lst)
    return out


def compare(a, b, gap, limit, pair):
    """Step by step, one stream against the other. Times from an anchor: the first step, and again
    after every pause the two share (both intervals over `gap`), since how long a pause lasts
    depends on when each host got there. A forward-back pair of steps closer than `pair` that
    only one stream has is passed over and counted: at a reversal, where the speed is nil, the
    smallest difference decides whether such a pair falls within the step+dir+step filter
    (0.75 ms) and is cancelled, or not. (diffs, directions differing, pairs, the first place they
    part or None)."""
    diffs, dirs, pairs, first, over = [], 0, [0, 0], None, []
    i = j = 0
    ia = ib = 0

    def is_pair(s, k):
        return k + 1 < len(s) and s[k][1] != s[k + 1][1] and s[k + 1][0] - s[k][0] < pair

    anchor_next = True
    while i < len(a) and j < len(b):
        if anchor_next or (i > 0 and j > 0 and a[i][0] - a[i - 1][0] > gap and b[j][0] - b[j - 1][0] > gap):
            na, nb = a[i][0], b[j][0]
        else:
            na, nb = ia, ib
        dd = abs((a[i][0] - na) - (b[j][0] - nb))
        if a[i][1] == b[j][1] and (dd <= limit or not (is_pair(a, i) or is_pair(b, j))):
            ia, ib, anchor_next = na, nb, False
            diffs.append(dd)
            if dd > limit:
                over.append((i, j, dd, a[i][0], b[j][0]))
            i += 1
            j += 1
            continue
        # (a pair passed over: the next step anchors anew if this one would have)
        if is_pair(a, i):
            pairs[0] += 1
            anchor_next = anchor_next or (na, nb) != (ia, ib)
            i += 2
            continue
        if is_pair(b, j):
            pairs[1] += 1
            anchor_next = anchor_next or (na, nb) != (ia, ib)
            j += 2
            continue
        if a[i][1] != b[j][1]:
            dirs += 1
        first = (i, j, dd, a[i][1], b[j][1], a[i][0], b[j][0])
        break
    return diffs, dirs, pairs, first, over


def main():
    args = sys.argv[1:]
    freq, gap_s, limit = 180e6, 0.05, 50.0
    if '--freq' in args:
        freq = float(args[args.index('--freq') + 1])
    if '--gap' in args:
        gap_s = float(args[args.index('--gap') + 1])
    if '--limit-us' in args:
        limit = float(args[args.index('--limit-us') + 1])
    ks, koids = steps(parse(args[0]))
    k_homed = steps.homed
    ms, moids = steps(parse(args[1]))
    m_homed = steps.homed
    if '--raw' in args:
        # microklippy's steps before compression in place of what its log says the board ran
        ms = raw_steps(args[args.index('--raw') + 1])
        m_homed = raw_steps.homed
        print("microklippy's steps: before its step compression (%s)" % args[args.index('--raw') + 1])
    ok = True
    if koids != moids:
        print('stepper oids differ: klipper %s microklippy %s' % (koids, moids))
        ok = False
    if '--after-homing' in args:
        # only what follows each stepper's last homing (where each host homed from may differ)
        ks = {o: v[k_homed.get(o, 0):] for o, v in ks.items()}
        ms = {o: v[m_homed.get(o, 0):] for o, v in ms.items()}
        print('compared: the steps after each stepper\'s last homing')
    us = lambda ticks: ticks / freq * 1e6
    for o in koids:
        a, b = ks.get(o, []), ms.get(o, [])
        diffs, dirs, pairs, first, over = compare(a, b, gap_s * freq, limit * freq / 1e6, 0.0015 * freq)
        diffs.sort()
        q = lambda f: us(diffs[int((len(diffs) - 1) * f)]) if diffs else 0.
        net = lambda lst: sum(1 if d else -1 for _, d in lst)
        good = first is None and not over and len(a) - 2 * pairs[0] == len(b) - 2 * pairs[1]
        ok = ok and good
        print('stepper oid %d: steps klipper %d microklippy %d (net %+d / %+d); forward-back pairs only one has: %d / %d; '
              'step times differ: median %.2f us, 99%% %.2f, 99.9%% %.2f, at most %.2f%s'
              % (o, len(a), len(b), net(a), net(b), pairs[0], pairs[1], q(0.5), q(0.99), q(0.999), q(1.0), '' if good else '  <-- DIFFERS'))
        for i, j, dd, ca, cb in over[:3]:
            print('    over the limit: step %d / %d by %.2f us at %.3f s / %.3f s of board time' % (i, j, us(dd), ca / freq, cb / freq))
        if len(over) > 3:
            print('    ... %d steps over the limit in all' % len(over))
        if first:
            i, j, dd, da, db, ca, cb = first
            print('    first parting: step %d / %d (%.2f us, dir %d / %d) at %.3f s / %.3f s of board time'
                  % (i, j, us(dd), da, db, ca / freq, cb / freq))
        elif len(a) - 2 * pairs[0] != len(b) - 2 * pairs[1]:
            print('    the same up to the shorter one\'s end; the other has %d more' % abs((len(a) - 2 * pairs[0]) - (len(b) - 2 * pairs[1])))
    print('RESULT: %s (counts and directions identical but for forward-back pairs, step times within %.1f us)' % ('MATCH' if ok else 'DIFFER', limit))
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
