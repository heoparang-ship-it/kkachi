"""관절 가동 범위 간섭 검사: 실제 출력 STL + 서보/혼 모델을 관절대로 돌려 겹침을 찾는다."""
import json, sys, numpy as np, trimesh, itertools
sys.path[:0]=['hardware_runtime']
from feetech_bus import CAD_SHAFT_DOT_MJCF, SAFE_JOINT_MIN_RAD as LO, SAFE_JOINT_MAX_RAD as HI
d=json.load(open('evt_v3_manifest.json'))
_sm=trimesh.load('stl_evt_v3_ref/ref_sc09_official.stl'); _sm.merge_vertices()
def _ears(b):
    v=b.vertices; out=[]
    for lo,hi in ((-5.95,17.35),):   # 귀 날개(얇은 판)는 덮개 계산이 과대평가라 제외, 따로 표면 검사
        sel=v[(v[:,0]>=lo)&(v[:,0]<=hi)]
        if len(sel)>4: out.append(trimesh.convex.convex_hull(sel))
    return out
_bodies=[]
for b in _sm.split(only_watertight=False):
    if b.extents.max()<=1: continue
    _bodies += [b] if b.is_watertight else _ears(b)
servo_ref=trimesh.util.concatenate(_bodies); horn_ref=trimesh.load('stl_evt_v3_ref/ref_sc09_horn.stl')
meshes={}; parent={}  # node -> (joint id or None, parent node)
for p in d['parts']: meshes[p['name']]=trimesh.load('print/'+p['name']+'.stl')
J={}
for s in d['ref_servos']:
    M=np.array(s['matrix4']).reshape(4,4)
    meshes[f"servo{s['id']}"]=servo_ref.copy().apply_transform(M)
    Rz=trimesh.transformations.rotation_matrix(np.radians(s['horn_angle_deg']),[0,0,1])
    meshes[f"horn{s['id']}"]=horn_ref.copy().apply_transform(M@Rz)
    parent[f"servo{s['id']}"]=(None,s['holder'])
    parent[f"horn{s['id']}"]=(s['id'],s['holder'])   # horn rotates with joint, attached at holder side chain
    parent[s['driven']]=(s['id'],s['holder'])
    J[s['id']]=(np.array(s['origin'],float),np.array(s['shaft_dir'],float))
# static attachments for fixed parts (shells, head pieces, inlays) -> find holder by name
fixed={'torso_shell_front':'torso_core_chassis','torso_shell_rear':'torso_core_chassis','head_shell_front':'head_shell_rear',
 'head_faceplate':'head_shell_rear','head_lens_barrel':'head_shell_rear','head_lens_glass':'head_shell_rear','head_iris_blades':'head_shell_rear',
 'head_lens_aux':'head_shell_rear','head_lens_aux_glass':'head_shell_rear','head_power_led':'head_shell_rear',
 'wing_left_sapphire':'wing_left_black','wing_right_sapphire':'wing_right_black','tail_sapphire_tip':'tail_black_bar'}
for k,v in fixed.items(): parent[k]=(None,v)
def chain(n):
    out=[]
    while n in parent:
        jid,pn=parent[n]
        if jid: out.append(jid)
        n=pn
    return out  # joints from node up to root
def pose(q):
    T={}
    for n in meshes:
        M=np.eye(4)
        for jid in reversed(chain(n)):  # root first
            o,a=J[jid]; ang=CAD_SHAFT_DOT_MJCF[jid-1]*q[jid-1]
            M=M@trimesh.transformations.rotation_matrix(ang,a,o)
        T[n]=M
    return T
# bolted/designed contact pairs to ignore: servo & its holder, horn & driven part, horn & servo, fixed attachments
ign=set()
for s in d['ref_servos']:
    i=s['id']; ign|={frozenset((f'servo{i}',s['holder'])),frozenset((f'horn{i}',s['driven'])),frozenset((f'horn{i}',f'servo{i}'))}
for k,v in fixed.items(): ign.add(frozenset((k,v)))
names=list(meshes)
import manifold3d as mf
MF={}
def tomf(m):
    if m.is_watertight:
        x=mf.Manifold(mf.Mesh(vert_properties=np.asarray(m.vertices,np.float32),tri_verts=np.asarray(m.faces,np.uint32)))
        if x.status()==mf.Error.NoError: return x
    parts=[b if b.is_watertight else trimesh.convex.convex_hull(b.vertices) for b in m.split(only_watertight=False) if b.extents.max()>1]
    out=None
    for b in parts:
        x=mf.Manifold(mf.Mesh(vert_properties=np.asarray(b.vertices,np.float32),tri_verts=np.asarray(b.faces,np.uint32)))
        assert x.status()==mf.Error.NoError
        out=x if out is None else out+x
    return out
for n,m in meshes.items(): MF[n]=tomf(m)
def clashes(q, tol=1.0, only=None):
    """겹친 부피(mm3)가 tol보다 큰 쌍. only: 움직이는 부품 이름 집합(속도용)"""
    T=pose(q); W={}; B={}
    for n in names:
        M=T[n]; W[n]=MF[n].transform(M[:3,:].tolist()); bb=W[n].bounding_box(); B[n]=(np.array(bb[:3]),np.array(bb[3:]))
    res={}
    for a,b in itertools.combinations(names,2):
        if frozenset((a,b)) in ign: continue
        if only is not None and a not in only and b not in only: continue
        if np.any(B[a][0]>B[b][1]) or np.any(B[b][0]>B[a][1]): continue
        v=(W[a]^W[b]).volume()
        if v>tol: res[(a,b)]=round(v,1)
    return res
if __name__=='__main__' and False:
    home=np.array([0,0,.04,-.08,.04,0,0,.04,-.08,.04,0,0,0,.32,.32,0],float)
    print('rest pose (q=0):',clashes(np.zeros(16)))
    print('home pose:',clashes(home))
    worst={}
    for j in range(16):
        for a in np.linspace(LO[j],HI[j],9):
            q=home.copy(); q[j]=a; c=clashes(q)
            for k,v in c.items():
                key=(j+1,)+k
                if v>worst.get(key,(0,0))[0]: worst[key]=(v,round(float(a),2))
    print('single-joint sweep worst:'); [print('  ID',k[0],k[1:],'depth mm',v[0],'at rad',v[1]) for k,v in sorted(worst.items())]
    import json as js; js.dump({str(k):v for k,v in worst.items()},open('/tmp/rom_single.json','w'))

def sweep_single(home, steps=9):
    worst={}
    for j in range(16):
        for a in np.linspace(LO[j],HI[j],steps):
            q=home.copy(); q[j]=a
            for k,v in clashes(q).items():
                key=(j+1,)+k
                if v>worst.get(key,(0,0))[0]: worst[key]=(v,round(float(a),2))
    return worst
