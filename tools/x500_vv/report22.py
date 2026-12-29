"""Native samples and same-input baseline comparisons for V&V 0.2.2."""
from base64 import b64encode
import numpy as np
from common import HERE, digest, load, write_rows
from analyze import derive, stats
from charts import fonts, plt, K, G, ERR, INK
from jinja2 import Environment, FileSystemLoader, StrictUndefined
from weasyprint import HTML


def baseline(out, plan, pairs, plots, manifest):
    old, rows = {}, []
    for version in ("director","previous"):
        base = out/version
        if not base.exists():
            continue
        desc = load(base/"baseline.json")
        if desc["exe"] != manifest["executable_sha256"]:
            raise ValueError("Baseline harness mismatch")
        for f, sha in desc["hashes"].items():
            if digest(base/f) != sha:
                raise ValueError(f"Changed comparison input: {f}")
        for key, (k,g) in pairs.items():
            path = base/key/"kestrel.csv"
            if not path.exists():
                continue
            for f in ("commands.csv","request.json","wind.json","variant.json"):
                src = out/"raw"/key/f
                if src.exists() and digest(path.parent/f) != digest(src):
                    raise ValueError(f"Different {key} {f}")
            a = np.genfromtxt(path, names=True, delimiter=",")
            if not np.array_equal(k["step"],a["step"]) or not np.allclose(k["time_s"],a["time_s"]):
                raise ValueError("Inconsistent time grid")
            d = {c:a[c] for c in a.dtype.names}
            case = plan["cases"][key]
            derive(d,plan,case)
            old.setdefault(key,{})[version] = d
            ix = slice(case.get("score_after_tick",0),None)
            for ch in case.get("gates", plots[key]):
                if ch not in d:
                    continue
                def metric(x):
                    return stats(x[ch][ix],g[ch][ix],g["time_s"][ix])["nrmse_pct"]
                rows.append(dict(case=key,channel=ch,revision=desc["revision"][:7],
                                 old_pct=metric(d),new_pct=metric(k)))
    if rows:
        write_rows(out/"comparison.csv",rows)
    return old,rows


def render(out,r,m,p,pairs,channels,plots):
    fonts()
    labels = dict(channels,energy=("旋翼动能","J"),work=("气动阻力累计功","J"))
    old,rows = baseline(out,p,pairs,plots,m)
    dest = out/"curves"
    dest.mkdir(exist_ok=True)
    images = {}
    def panel(key,ch,ax,err,caption):
        k,g = pairs[key]
        t = g["time_s"]
        for a in (ax,err):
            a.grid(color="#dbe4ec",lw=.55)
            a.spines[["top","right","left"]].set_visible(False)
            a.spines["bottom"].set_color("#bfccd6")
            a.tick_params(labelsize=9,length=0,pad=5)
            a.set_xlim(0,t[-1])
        if key in old and "director" in old[key] and ch in old[key]["director"]:
            ax.plot(t,old[key]["director"][ch],color="#98a3b1",lw=1.4,ls=":")
        ax.plot(t,g[ch],color=G,lw=2.7)
        ax.plot(t,k[ch],color=K,lw=1.55,ls="--")
        ax.tick_params(labelbottom=False)
        ax.set_title(caption+"   /   "+labels[ch][1],fontsize=10.5,loc="left",weight="bold")
        err.plot(t,k[ch]-g[ch],color=ERR,lw=1.)
        err.axhline(0,color="#8398ac",lw=.45)
        err.set_xlabel("t  (s)",fontsize=9,labelpad=1)
    def plot(name,fields,cols):
        n=(len(fields)+cols-1)//cols
        f=plt.figure(figsize=(5.55*cols,3.1*n+.62))
        grid=f.add_gridspec(n,cols,left=.072,right=.98,top=1-.59/f.get_figheight(),
                            bottom=.49/f.get_figheight(),hspace=.55,wspace=.23)
        for j,(key,ch,caption) in enumerate(fields):
            gg=grid[j//cols,j%cols].subgridspec(2,1,height_ratios=[3,1],hspace=.12)
            panel(key,ch,f.add_subplot(gg[0]),f.add_subplot(gg[1]),caption)
        for x,txt,col in [(.07,"Gazebo 8.16",G),(.30,"Kestrel 0.2.2",K),(.54,"K − G  下方误差",ERR),
                          (.78,"0.2 回放（如有）","#748396")]:
            f.text(x,1-.21/f.get_figheight(),txt,color=col,fontsize=10,weight="bold")
        path=dest/(name+".png")
        f.savefig(path,dpi=145)
        plt.close(f)
        images[name]="data:image/png;base64,"+b64encode(path.read_bytes()).decode()
    for key,keys in plots.items():
        plot(key,[(key,ch,labels[ch][0]) for ch in keys],2)
    for name,fields in [("overview",[("D01","thrust"),("D02","w0"),("D03","dh"),("D04","dp"),
                                       ("D05","dq"),("D06","dr"),("D07","vn"),("D08","ve")]),
                        ("extended",[("D09","q"),("D10","p"),("D11","dp"),("D12","dp"),
                                     ("D13","fy"),("D14","thrust"),("D15","dr"),("D15","energy")])]:
        plot(name,[(key,ch,key+"   "+labels[ch][0]) for key,ch in fields],2)
    rho = [load(out/"raw"/key/"jsbsim_ic.json")["atmosphere/rho-slugs_ft3"]*14.59390294/.3048**3
           for key in ("D02","D14")]
    press=[float((out/"raw"/key/"atmosphere.txt").read_text().split()[0]) for key in ("D02","D14")]
    diff=[max(abs(a["thrust"]-b["thrust"])) for a,b in zip(pairs["D02"],pairs["D14"])]
    env=Environment(loader=FileSystemLoader(HERE),undefined=StrictUndefined,autoescape=True)
    doc=env.get_template("report22.html").render(r=r,m=m,p=p,images=images,rows=rows,plots=plots,
                                                labels=labels,rho=rho,press=press,diff=diff)
    (out/"report.html").write_text(doc,encoding="utf8")
    HTML(string=doc).write_pdf(out/"report.pdf")
