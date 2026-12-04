import collections
c=collections.defaultdict(list)
for l in open("/tmp/bridge_slow_pub.log"):
    p=l.split(); c[(p[3],p[4])].append(float(p[1]))
for k,v in sorted(c.items(), key=lambda x:-len(x[1])): print(len(v), "slow, max %.0f ms, >100ms: %d" % (max(v), sum(x>100 for x in v)), k)
