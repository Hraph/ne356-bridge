import sys, importlib.util
spec = importlib.util.spec_from_file_location("d", __import__("os").path.join(__import__("os").path.dirname(__file__), "decode.py"))
d = importlib.util.module_from_spec(spec); spec.loader.exec_module(d)
def ck(bs): return sum(bs[:-1]) & 0xFF == bs[-1]
for path in sys.argv[1:]:
    t,c0,c1 = d.load(path)
    bs = d.decode(t, c1 if c1[0]==1 else c0)
    stream = [(s,b) for s,b,ok in bs]
    # split into packets: 5-byte FF... commands and 15-byte replies
    pk=[]; i=0
    while i < len(stream):
        if stream[i][1]==0xFF and i+5<=len(stream):
            pk.append(('C',stream[i][0],[x[1] for x in stream[i:i+5]])); i+=5
        else:
            seg=[x[1] for x in stream[i:i+15]]; pk.append(('R',stream[i][0],seg)); i+=15
    print(f"### {path}  ({len(pk)} paquets)")
    lastR=None; cmds={}
    for k,s,p in pk:
        h=" ".join(f"{x:02X}" for x in p)
        if k=='C':
            cmds[h]=cmds.get(h,0)+1
            if p[1:4]!=[0,0,0xC0]: print(f"  {s:8.3f} CMD {h}{'' if ck(p) else '  [CKSUM?]'}")
        else:
            if len(p)<15: continue
            if p!=lastR:
                if lastR: diff=" ".join("^^" if a!=b else "  " for a,b in zip(p,lastR))
                print(f"  {s:8.3f} REP {h}{'' if ck(p) else '  [CKSUM?]'}")
                if lastR: print(f"               {diff}")
                lastR=p
    print("  commandes:", cmds)
