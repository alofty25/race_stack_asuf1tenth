import json, re, sys
M = '/home/latofa/ws/src/race_stack/supervisor/stack_master/maps/'
for name in sys.argv[1:]:
    n = len(json.load(open(M + name + '/global_waypoints.json'))['global_traj_wpnts_iqp']['wpnts'])
    for f in ('speed_scaling.yaml', 'ot_sectors.yaml'):
        p = M + name + '/' + f; s = open(p).read()
        s2 = re.sub(r'(end: )\d+', lambda m: m.group(1) + str(n - 1), s); open(p, 'w').write(s2)
        print(name, f, 'end ->', n - 1, '(single sector)' if s.count('end:') == 1 else '(CHECK: several sectors)')
