"""서보 귀(얇은 판, 실제 공장 모델 표면) 가 출력 부품 안으로 들어가 있는지 빠르게 검사."""
import json, sys, numpy as np, trimesh
d=json.load(open('evt_v3_manifest.json'))
sm=trimesh.load('stl_evt_v3_ref/ref_sc09_official.stl'); sm.merge_vertices()
ear=[b for b in sm.split(only_watertight=False) if b.extents.max()>1 and not b.is_watertight][0]
pts_local,_=trimesh.sample.sample_surface_even(ear, 6000)
parts={p['name']:trimesh.load('print/'+p['name']+'.stl') for p in d['parts']}
rows=[]
for s in d['ref_servos']:
    M=np.array(s['matrix4']).reshape(4,4); pts=trimesh.transform_points(pts_local,M)
    for n,m in parts.items():
        lo,hi=m.bounds; sel=np.all((pts>lo-0.3)&(pts<hi+0.3),axis=1)
        if sel.sum()==0: continue
        P=pts[sel]; _,dist,_=trimesh.proximity.closest_point(m,P)
        inside=m.contains(P)
        deep=float(dist[inside].max()) if inside.any() else 0.0
        gap=float(dist[~inside].min()) if (~inside).any() else 0.0
        rows.append((deep, s['id'], n, int(inside.sum()), gap))
rows.sort(reverse=True)
for r in rows[:20]: print(f"servo{r[1]:>2} 귀 vs {r[2]:<24} 파고든 깊이 {r[0]:.2f}mm 점 {r[3]:>4}  최소틈 {r[4]:.2f}mm")
