#!/usr/bin/env python3
# Compares what two Klipper hosts sent to the same board, from two decoded
# message logs: Klipper's (a scribbler capture's messages.txt) and
# microklippy's (--log). Checks the configuration command by command, the
# initial commands, and each homing move: its trigger setup, its steps (as
# step times from the move's start), and what follows the trigger.
#
# usage: compare_wirelogs.py KLIPPER_MESSAGES MICROKLIPPY_LOG [--freq HZ]
#
# This file is part of microklippy and may be distributed under the terms
# of the GNU GPLv3 license.
import re, sys

LINE = re.compile(r'^\s*([\d.]+)\s+(\S+)\s+(->|<-)\s+(?:seq=[0-9a-f]+\s+)?(.*)$')

def parse(path):
    events = []
    for line in open(path):
        m = LINE.match(line)
        if not m:
            continue
        t, chip, d, rest = m.groups()
        if rest.startswith('('):
            continue
        parts = rest.split()
        name, params = parts[0], {}
        for p in parts[1:]:
            k, _, v = p.partition('=')
            try:
                params[k] = int(v)
            except ValueError:
                params[k] = v
        events.append((float(t), d, name, params, rest))
    # from the last connection on
    start = 0
    for i, e in enumerate(events):
        if e[1] == '->' and e[2] == 'identify' and e[3].get('offset') == 0:
            start = i
    return events[start:]

def text(name, params, skip=()):
    return ' '.join([name] + ['%s=%s' % (k, v) for k, v in params.items() if k not in skip])

def board_clock_fn(events):
    # host time -> board clock, from the clock answers (linear between them)
    pts = [(t, p['clock']) for t, d, n, p, _ in events if d == '<-' and n == 'clock']
    hi = 0
    ext = []
    last = None
    for t, c in pts:
        if last is not None:
            delta = (c - last) & 0xffffffff
            hi_c = ext[-1][1] + delta
        else:
            hi_c = c
        ext.append((t, hi_c))
        last = c
    def f(t):
        if len(ext) < 2:
            return None
        for (t0, c0), (t1, c1) in zip(ext, ext[1:]):
            if t <= t1:
                return c0 + (t - t0) * (c1 - c0) / (t1 - t0)
        (t0, c0), (t1, c1) = ext[-2], ext[-1]
        return c0 + (t - t0) * (c1 - c0) / (t1 - t0)
    return f

def section(events, first, last):
    out, on = [], False
    for e in events:
        if e[1] != '->':
            continue
        if e[2] == first:
            on = True
        if on:
            out.append(e)
        if on and e[2] == last:
            break
    return out

def homing_segments(events):
    segs, cur = [], None
    for e in events:
        if e[1] == '->' and e[2] == 'trsync_start':
            cur = []
            segs.append(cur)
        if cur is not None:
            cur.append(e)
    return segs

def all_steps(events):
    # every step of every stepper: oid -> [(event index, clock, dir)], from
    # queue_step / set_next_step_dir / reset_step_clock across the whole log
    last, d, out = {}, {}, {}
    for i, (t, dr, n, p, _) in enumerate(events):
        if dr != '->':
            continue
        oid = p.get('oid')
        if n == 'reset_step_clock':
            last[oid] = p['clock']
        elif n == 'set_next_step_dir':
            d[oid] = p['dir']
        elif n == 'queue_step':
            c = last.get(oid, 0)
            iv, add = p['interval'], p['add']
            lst = out.setdefault(oid, [])
            for _ in range(p['count']):
                c += iv
                lst.append((i, c, d.get(oid)))
                iv += add
            last[oid] = c
    return out

def runs_in(steps, lo, hi, reset_at):
    # the steps of events lo..hi, split into the homing part and what follows the reset
    home = [(c, dd) for i, c, dd in steps if lo <= i < hi and (reset_at is None or i < reset_at)]
    rest = [(c, dd) for i, c, dd in steps if lo <= i < hi and reset_at is not None and i > reset_at]
    return home, rest

def compare(a_path, b_path, freq):
    A, B = parse(a_path), parse(b_path)
    ok = True
    print('# Configuration (allocate_oids .. finalize_config)')
    ca = [text(n, p) for _, _, n, p, _ in section(A, 'allocate_oids', 'finalize_config')]
    cb = [text(n, p) for _, _, n, p, _ in section(B, 'allocate_oids', 'finalize_config')]
    same = ca == cb
    ok &= same
    print('  %d commands each side: %s' % (len(ca), 'IDENTICAL' if same else 'DIFFERENT'))
    if not same:
        for x, y in zip(ca, cb):
            if x != y:
                print('   klipper:     %s\n   microklippy: %s' % (x, y))
    print('# Initial commands (after finalize_config), clock as lead over the board clock when sent')
    fa, fb = board_clock_fn(A), board_clock_fn(B)
    def inits(E, f):
        out, on = [], False
        for t, d, n, p, _ in E:
            if d != '->':
                continue
            if n == 'finalize_config':
                on = True
                continue
            if on and n == 'get_config':
                break
            if on:
                lead = (p['clock'] - f(t)) / freq if f(t) is not None else None
                out.append((text(n, p, ('clock',)), lead))
        return out
    ia, ib = inits(A, fa), inits(B, fb)
    for (x, la), (y, lb) in zip(ia, ib):
        s = x == y
        if x.startswith('query_analog_in'):
            pass
        ok &= s
        print('  %-4s %s  lead klipper %.3f s, microklippy %.3f s' % ('same' if s else 'DIFF', x, la or 0, lb or 0))
    if len(ia) != len(ib):
        ok = False
        print('  DIFF count %d vs %d' % (len(ia), len(ib)))
    print('# Homing moves')
    sa, sb = homing_segments(A), homing_segments(B)
    sta, stb = all_steps(A), all_steps(B)
    def bounds(E):
        idx = [i for i, e in enumerate(E) if e[1] == '->' and e[2] == 'trsync_start'] + [len(E)]
        return list(zip(idx, idx[1:]))
    ba, bb = bounds(A), bounds(B)
    print('  %d homing moves in Klipper\'s log, %d in microklippy\'s' % (len(sa), len(sb)))
    ok &= len(sa) == len(sb)
    worst_us = 0.
    for k, (ga, gb) in enumerate(zip(sa, sb)):
        ea = [e for e in ga if e[1] == '->' and e[2] == 'endstop_home'][0][3]
        eb = [e for e in gb if e[1] == '->' and e[2] == 'endstop_home'][0][3]
        ta = [e for e in ga if e[1] == '->' and e[2] == 'trsync_start'][0][3]
        tb = [e for e in gb if e[1] == '->' and e[2] == 'trsync_start'][0][3]
        c0a, c0b = ea['clock'], eb['clock']
        same_home = text('endstop_home', ea, ('clock',)) == text('endstop_home', eb, ('clock',))
        # rest_ticks can differ by one tick from rounding a print time to the clock
        if not same_home:
            ea2 = dict(ea); eb2 = dict(eb)
            if abs(ea2.pop('rest_ticks') - eb2.pop('rest_ticks')) <= 1 and text('endstop_home', ea2, ('clock',)) == text('endstop_home', eb2, ('clock',)):
                same_home = 'within 1 tick'
        tsa = (ta['report_ticks'], ta['report_clock'] - c0a, ta['expire_reason'])
        tsb = (tb['report_ticks'], tb['report_clock'] - c0b, tb['expire_reason'])
        stepper = [e for e in ga if e[2] == 'stepper_stop_on_trigger'][0][3]['oid']
        print('  move %d (stepper oid %d): endstop_home %s; trsync_start %s' % (
            k + 1, stepper, 'same' if same_home is True else (same_home or 'DIFFERENT %s / %s' % (ea, eb)),
            'same' if tsa == tsb else 'DIFFERENT %s / %s' % (tsa, tsb)))
        ok &= bool(same_home) and tsa == tsb
        # enable pin
        ena = [e[3] for e in ga if e[2] == 'queue_digital_out']
        enb = [e[3] for e in gb if e[2] == 'queue_digital_out']
        if ena or enb:
            da = [(p['oid'], p['on_ticks'], p['clock'] - c0a) for p in ena]
            db = [(p['oid'], p['on_ticks'], p['clock'] - c0b) for p in enb]
            s = [(x[0], x[1]) for x in da] == [(x[0], x[1]) for x in db]
            ok &= s
            print('    enable pin %s: klipper %s, microklippy %s (oid, value, clock from the move start)' % ('same' if s else 'DIFFERENT', da, db))
        def split(E, st, b):
            lo, hi = b
            reset = next((i for i in range(lo, hi) if E[i][1] == '->' and E[i][2] == 'reset_step_clock' and E[i][3].get('oid') == stepper), None)
            trig = next((E[i][3]['clock'] for i in range(lo, hi) if E[i][1] == '<-' and E[i][2] == 'trsync_state' and E[i][3].get('can_trigger') == 0), None)
            home, rest = runs_in(st.get(stepper, []), lo, hi, reset)
            if hi == len(E):
                rest = []  # after the last homing move: other moves, not a retract
            return home, rest, trig
        ha, xa, trig_a = split(A, sta, ba[k])
        hb, xb, trig_b = split(B, stb, bb[k])
        # the trigger's clock is 32 bits; steps compared by their low 32 bits too
        exe_a = [c for c, _ in ha if trig_a is None or ((trig_a - c) & 0xffffffff) < 0x80000000]
        exe_b = [c for c, _ in hb if trig_b is None or ((trig_b - c) & 0xffffffff) < 0x80000000]
        if ha and hb:
            delay_a, delay_b = ha[0][0] - c0a, hb[0][0] - c0b
            rel_a = [c - ha[0][0] for c, _ in ha]
            rel_b = [c - hb[0][0] for c, _ in hb]
            diffs = [abs(x - y) for x, y in zip(rel_a, rel_b)]
            mx = max(diffs) if diffs else 0
            worst_us = max(worst_us, mx / freq * 1e6)
            s_ = len(exe_a) == len(exe_b) and ha[0][1] == hb[0][1]
            ok &= s_
            print('    homing: first step %.3f ms (klipper) / %.3f ms (microklippy) after endstop_home\'s clock' % (delay_a / freq * 1e3, delay_b / freq * 1e3))
            print('      steps before the trigger: klipper %d, microklippy %d%s; sent in all: %d / %d; dir %s / %s' % (
                len(exe_a), len(exe_b), '' if s_ else '  <- DIFFERENT', len(ha), len(hb), ha[0][1], hb[0][1]))
            print('      step times from the first step differ by at most %d ticks (%.2f us)' % (mx, mx / freq * 1e6))
        if xa or xb:
            rel_a = [c - xa[0][0] for c, _ in xa] if xa else []
            rel_b = [c - xb[0][0] for c, _ in xb] if xb else []
            diffs = [abs(x - y) for x, y in zip(rel_a, rel_b)]
            mx = max(diffs) if diffs else 0
            worst_us = max(worst_us, mx / freq * 1e6)
            s_ = len(xa) == len(xb) and (not xa or xa[0][1] == xb[0][1])
            ok &= s_
            print('    retract: steps klipper %d, microklippy %d%s; step times from the first step differ by at most %d ticks (%.2f us)' % (
                len(xa), len(xb), '' if s_ else '  <- DIFFERENT', mx, mx / freq * 1e6))
        def qsteps(g, last):
            out = []
            for _, d, n, p, _ in g:
                if last and n == 'reset_step_clock' and p.get('oid') == stepper:
                    break
                if n == 'queue_step' and p['oid'] == stepper:
                    out.append((p['interval'], p['count'], p['add']))
            return out[1:]
        qa = qsteps(ga, k == len(sa) - 1)
        qb = qsteps(gb, k == len(sb) - 1)
        common = len(set(qa) & set(qb))
        print('    queue_step commands: klipper %d, microklippy %d; %d of Klipper\'s (interval, count, add) also in microklippy\'s' % (len(qa), len(qb), sum(1 for q in qa if q in set(qb))))
        # after the trigger
        def after(g):
            out, on = [], False
            for t, d, n, p, _ in g:
                if d == '<-' and n == 'trsync_state' and p.get('can_trigger') == 0:
                    on = True
                if on and d == '->' and n not in ('queue_step', 'set_next_step_dir', 'get_clock', 'trsync_set_timeout'):
                    out.append(text(n, p))
                if on and d == '<-' and n in ('stepper_position',):
                    out.append('<- ' + text(n, p))
                if on and n == 'reset_step_clock':
                    break
            return out
        aa, ab = after(ga), after(gb)
        s = aa == ab
        ok &= s
        print('    after the trigger: %s' % ('same: ' + ' | '.join(aa) if s else 'DIFFERENT\n      klipper:     %s\n      microklippy: %s' % (aa, ab)))
    print('# Worst step time difference: %.2f us' % worst_us)
    print('RESULT: %s' % ('MATCH' if ok else 'DIFFERENCES (see above)'))
    return ok

if __name__ == '__main__':
    args = sys.argv[1:]
    freq = 180e6
    if '--freq' in args:
        i = args.index('--freq')
        freq = float(args[i + 1])
        del args[i:i + 2]
    if len(args) != 2:
        print(__doc__ or 'usage: compare_wirelogs.py KLIPPER_MESSAGES MICROKLIPPY_LOG [--freq HZ]')
        sys.exit(2)
    sys.exit(0 if compare(args[0], args[1], freq) else 1)
