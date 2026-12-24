"""Preserve pilot, then rank other nontrivial starts by footprint / squared distance."""
import math, json, re
def selection(rows):
    pilot=['25','23','19']
    pool={str(r['episode_id']):r for r in rows}
    assert len(pool)==51
    def evaluate(t):
        dist=math.dist(t['start_pose']['start_position'],t['pose'][0])
        area=float(re.search(r'=([\d.]+) squares',t['size'])[1])
        return dist,area,area/dist**2
    candidates=[k for k,r in pool.items() if k not in pilot and 20<evaluate(r)[0]<=50]
    ranked=sorted(candidates,key=lambda k:(-evaluate(pool[k])[2],int(k)))
    assert len(ranked)>=17
    return [pool[k] for k in pilot+ranked[:17]]
if __name__=='__main__':
    import sys
    for r in selection(json.load(open(sys.argv[1]))):
        print(r['episode_id'],r['true_name'],r['size'],round(math.dist(r['start_pose']['start_position'],r['pose'][0]),1))
