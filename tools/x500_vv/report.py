"""Write a portable HTML report, a print PDF and inspectable PNGs from one score."""

from base64 import b64encode
from importlib.metadata import version

from jinja2 import Environment, FileSystemLoader, StrictUndefined
from weasyprint import CSS, HTML
from weasyprint.text.fonts import FontConfiguration

import charts
from common import HERE, digest, load, save


def number(value, digits=4):
    """Keep small nonzero errors visible, including round-off at steady state."""
    if value is None:
        return "—"
    return format(value, f".{digits}g").replace("e-0", "e-").replace("-", "−")


def fixed(value, digits=3):
    text = format(value, f".{digits}f")
    return text.lstrip("-") if float(text) == 0 else text.replace("-", "−")


def cursor_data(pairs, plots, boxes):
    data = {}
    for name, (k, g) in pairs.items():
        data[name] = {"bounds": boxes[name], "channels": {
            field: [k[field].tolist(), g[field].tolist()] for field in plots[name]}}
    return data


def render(out, results, manifest, plan, pairs, channels, plots):
    regular, bold = charts.fonts()
    boxes = charts.draw(out, results, plan, pairs, channels, plots)
    images = (*plots, "transients", "overview", "motor_edges", "yaw_edge", "inertia", "coupling")
    assets = {name: "data:image/png;base64," + b64encode((out/"curves"/f"{name}.png").read_bytes()).decode("ascii")
              for name in images}
    results["report_environment"] = {p: version(p) for p in ("matplotlib", "Jinja2", "WeasyPrint")}
    results["report_environment"]["font_sha256"] = {p.name: digest(p) for p in (regular, bold)}
    save(out / "metrics.json", results)

    env = Environment(loader=FileSystemLoader(HERE), autoescape=True, undefined=StrictUndefined,
                      lstrip_blocks=True, trim_blocks=True)
    env.filters.update(num=number, f=fixed)
    template = env.get_template("report.html")
    cases = results["cases"]
    static = cases["D01"]["plateaus"]
    thrust = [r for r in static if r["channel"] == "thrust"]
    reaction = [r for r in static if r["channel"] == "reaction"]
    cross = out/"crosscheck/manifest.json"
    inputs = dict(r=results, m=manifest, p=plan, cases=cases, channels=channels, plots=plots, images=assets,
                  audit=load(out/"raw/alignment.json"), diag=results["diagnostics"],
                  bundled_repeat=cross.exists() and digest(cross) == results.get("repeat", {}).get("manifest_sha256"),
                  passed=sum(item["status"] == "pass" for item in cases.values()),
                  gated=sum(bool(item["gates"]) for item in cases.values()),
                  static=list(zip(thrust, reaction)),
                  worst_thrust=max(row["relative_pct"] for row in static if row["channel"] != "reaction"),
                  worst_reaction=max(abs(row["difference"]) for row in reaction if row["motor"] != "all"),
                  max_motor_time_diff=max(abs(row["diff_ms"]) for row in cases["D02"]["steps_response"]),
                  css=(HERE/"report.css").read_text(encoding="utf-8"))
    html = template.render(**inputs, printing=False, cursor=cursor_data(pairs, plots, boxes),
                           script=(HERE/"cursor.js").read_text(encoding="utf-8"))
    (out/"report.html").write_text(html, encoding="utf-8")

    # PDF uses internal navigation only, so it can be moved away from the CSV files.
    fc = FontConfiguration()
    faces = "".join(f'@font-face{{font-family:Report; font-weight:{weight}; src:url("{path.as_uri()}")}}'
                    for weight, path in ((400, regular), (700, bold)))
    stylesheet = CSS(string=faces, font_config=fc)
    doc = HTML(string=template.render(**inputs, printing=True)).render(stylesheets=[stylesheet], font_config=fc)
    doc.write_pdf(out/"report.pdf")
    print(f"HTML and PDF ({len(doc.pages)} pages): {out}")
