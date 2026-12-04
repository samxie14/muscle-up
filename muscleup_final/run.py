'''run.py   (final)

   Runs a test case offline (no ROS, no RViz) and prints what the
   questions ask about: do the hands stay on the bar, do the joints jump
   or oscillate, do any pass their limits, which arm reaches its limit
   first, and does the motion recover when the target comes back.

      python3 -m muscleup_final.run list
      python3 -m muscleup_final.run CASE [option=value ...]
      python3 -m muscleup_final.run compare CASE [option=value ...]   (every torso mode)
'''

import sys
import numpy as np

from muscleup_final.robot       import *
from muscleup_final.ik          import G1, MODES, TORSO
from muscleup_final.scenarios   import SCENARIOS, make


IKOPTS = ('mode', 'priority', 'damping')


def parse(args):
    '''["target=-1.0", "sync:=false", ...] -> {'target': -1.0, 'sync': False}'''
    opts = {}
    for a in args:
        (k, v) = a.replace(':=', '=').split('=', 1)
        if v.lower() in ('true', 'on', 'yes'):     v = True
        elif v.lower() in ('false', 'off', 'no'):  v = False
        else:
            try:               v = float(v)
            except ValueError: pass
        opts[k] = v
    return opts


def build(name, opts, chains=None):
    '''The scenario and the IK (already on the bar) for a case + options.'''
    sc = make(name, **{k: v for (k, v) in opts.items() if k not in IKOPTS})
    g1 = G1(chains or load_chains(), sc.target(0.0),
            mode=opts.get('mode', sc.mode),
            priority=opts.get('priority', True),
            damping=opts.get('damping', True))
    return (sc, g1)


def first_limit(locked, seen, straight, t):
    '''Once per arm: the first time any of its joints is held at a limit
    (seen), and the first time it goes straight, i.e. its elbow is held
    at the lockout (straight): that arm has run out of reach.'''
    msgs = []
    for s in SIDES:
        hit = [n for n in locked if n in ARM[s]]
        if hit and s not in seen:
            seen[s] = (t, hit[0])
            msgs.append(f"{s} arm: {', '.join(hit)} at its limit")
        if f'{s}_elbow_joint' in locked and s not in straight:
            straight[s] = t
            msgs.append(f"{s} arm straight (elbow at the lockout): out of reach")
    return msgs


def order(first):
    '''"right (t=2.17)", or "both together (t=3.49)", or "right (t=4.35), then left (...)".'''
    when = lambda s: first[s] if not isinstance(first[s], tuple) else first[s][0]
    what = lambda s: '' if not isinstance(first[s], tuple) else ', ' + first[s][1]
    arms = sorted(first, key=when)
    if len(arms) == 2 and abs(when(arms[0]) - when(arms[1])) < 0.05:
        return f"both arms together (t={when(arms[0]):.2f}{what(arms[0])})"
    txt = f"{arms[0]} (t={when(arms[0]):.2f}{what(arms[0])})"
    return txt + (f", then {arms[1]} (t={when(arms[1]):.2f}{what(arms[1])})" if len(arms) > 1 else '')


def run(name, opts, chains=None, quiet=False):
    (sc, g1) = build(name, opts, chains)
    (dt, T)  = (g1.dt, sc.period)
    say = (lambda *a: None) if quiet else print
    say(f"=== {name}: {sc.about}")
    say(f"    torso prescribes {', '.join(MODES[g1.mode])}"
        + ('' if g1.priority else '; EQUAL WEIGHTS') + ('' if g1.damping else '; NO DAMPING'))

    n = int(round(T / dt))
    (grip, torso, speed, jump) = (np.zeros(2), [], 0.0, 0.0)
    (worst, qprev, vprev, flips) = ((0.0, 0.0, None), g1.q.copy(), None, np.zeros(len(JOINTS)))
    (over, touched, seen, straight, loops) = (0.0, set(), {}, {}, [])

    # One loop with the full report, then two more to check it repeats.
    for k in range(3 * n):
        t   = (k + 1) * dt
        tg  = sc.target(t)
        out = g1.step(tg)
        if k >= n:
            loops.append(g1.q.copy())
            continue
        for txt in sc.note(t - dt, t):
            say(f"  t={t:5.2f}  {txt}")
        for txt in first_limit(out['locked'], seen, straight, t):
            say(f"  t={t:5.2f}  {txt}")

        # Hands, torso (prescribed components only).
        grip = np.maximum(grip, [np.linalg.norm(out['egrip'][0:3]), np.linalg.norm(out['egrip'][5:8])])
        e    = out['etorso']
        pos  = np.linalg.norm([e[i] for i in g1.mask if i < 3])
        torso.append(pos)
        if pos > worst[0]:
            worst = (pos, t, e.copy())

        # Joints: speed, one-step jump, velocity reversals, limits.
        v     = out['qdot'][6:]
        speed = max(speed, np.abs(v).max())
        jump  = max(jump, np.abs(g1.q - qprev).max())
        if vprev is not None:
            flips += (np.sign(v) != np.sign(vprev)) & (np.abs(v) > 0.05) & (np.abs(vprev) > 0.05)
        over  = max(over, np.max(np.maximum(QLO - g1.q, 0) + np.maximum(g1.q - QHI, 0)))
        touched |= {JOINTS[i] for i in range(len(JOINTS))
                    if min(g1.q[i] - QLO[i], QHI[i] - g1.q[i]) < 1e-6}
        (qprev, vprev) = (g1.q.copy(), v)

    # Recovery: the last time the torso was more than 2 cm off, and when
    # it was back within 1 cm.
    torso = np.array(torso)
    late  = np.nonzero(torso > 0.020)[0]
    rec   = None
    if len(late):
        back = np.nonzero(torso[late[-1]:] < 0.010)[0]
        rec  = (late[-1] * dt + dt, (late[-1] + back[0]) * dt + dt if len(back) else None)
    repeat = np.abs(np.array(loops[0:n]) - np.array(loops[n:2*n])).max()

    if quiet:
        return (grip, worst, g1)
    i = int(np.argmax(flips))
    print("  ---- summary")
    print(f"  hands on the bar   worst {1000*grip[0]:.1f} mm left, {1000*grip[1]:.1f} mm right")
    if worst[2] is not None:
        e = worst[2]
        print(f"  torso              worst {1000*worst[0]:.1f} mm off (t={worst[1]:.2f}): short by "
              f"x {1000*e[0]:+.0f}, y {1000*e[1]:+.0f}, z {1000*e[2]:+.0f} mm; "
              f"roll {np.degrees(e[3]):+.1f}, pitch {np.degrees(e[4]):+.1f}, yaw {np.degrees(e[5]):+.1f} deg"
              + ('' if len(g1.mask) == 6 else f"  ({', '.join(TORSO[k] for k in range(6) if k not in g1.mask)} free)"))
    print(f"  joints             max speed {speed:.2f} rad/s; max jump {jump:.3f} rad in one 10 ms step"
          + ("   <-- JUMP" if jump > 0.05 else ""))
    print(f"  oscillation        {int(flips[i])} velocity reversals ({JOINTS[i]})"
          + ("   <-- OSCILLATING" if flips[i] > 20 else "   (none)" if flips[i] == 0 else ""))
    print(f"  joint limits       worst overshoot {over:.4f} rad; reached: "
          + (', '.join(sorted(touched)) if touched else 'none'))
    if straight:
        print(f"  arm out of reach   {order(straight)}")
    if seen:
        print(f"  first arm joint    {order(seen)}")
    if rec:
        print(f"  recovery           last > 20 mm off at t={rec[0]:.2f}; "
              + (f"back within 10 mm {rec[1]-rec[0]:.2f} s later" if rec[1] else "never back within 10 mm"))
    print(f"  next loop          repeats to {repeat:.4f} rad"
          + ("  (settles into the same motion)" if repeat < 5e-3 else "   <-- DOES NOT REPEAT"))


def compare(name, opts):
    '''The same case in every torso mode: how far off the torso is, and
    how far the free components moved.'''
    chains = load_chains()
    print(f"=== compare torso modes: {name} " + ' '.join(f'{k}={v}' for (k, v) in opts.items()))
    print(f"  {'mode':8s} {'prescribes':28s} {'hands':>7s} {'torso':>8s}   free components at the worst moment")
    for mode in MODES:
        (grip, worst, g1) = run(name, dict(opts, mode=mode), chains, quiet=True)
        e    = worst[2] if worst[2] is not None else np.zeros(6)
        free = [f"{TORSO[k]} {1000*e[k]:+.0f}mm" if k < 3 else f"{TORSO[k]} {np.degrees(e[k]):+.1f}deg"
                for k in range(6) if k not in g1.mask]
        print(f"  {mode:8s} {','.join(MODES[mode]):28s} {1000*grip.max():5.1f}mm {1000*worst[0]:6.1f}mm   "
              + (', '.join(free) or '-'))


def main(argv):
    if not argv or argv[0] in ('list', '-h', '--help'):
        print(__doc__)
        print("Cases:")
        for (name, f) in SCENARIOS.items():
            print(f"  {name:12s} {(f.__doc__ or '').strip().splitlines()[0] if f.__doc__ else ''}")
        print(f"IK options: mode={'|'.join(MODES)}  priority=true|false  damping=true|false")
        return
    if argv[0] == 'compare':
        return compare(argv[1] if len(argv) > 1 else 'reach', parse(argv[2:]))
    run(argv[0], parse(argv[1:]))


if __name__ == '__main__':
    main(sys.argv[1:])
