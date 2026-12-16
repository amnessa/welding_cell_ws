#!/usr/bin/env python3
"""ADEP ilerleme panosu: adep_ilerleme.yaml -> adep_ilerleme.html (tek dosya, tarayıcıda açılır).

    python3 infographic/build_panel.py            # sayfayı yeniden üretir, özeti yazar
    python3 infographic/build_panel.py --check    # yalnızca veriyi denetler

Sayfa kendi kendine yeter (dışarıdan hiçbir şey yüklemez): e-postayla gönderilebilir, Google
Drive'a konabilir, tarayıcıdan "Yazdır > PDF" ile PDF yapılabilir. İçerik yalnızca YAML
dosyasından gelir; sayfayı elle düzenleme.
"""
from __future__ import annotations

import argparse
import datetime as dt
import html
import sys
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent

# durum -> (etiket, simge, renk). Renk hiçbir yerde tek başına anlam taşımaz: yanında simge ve yazı var.
GOREV = {
    "tamam": ("Tamamlandı", "✓", "#0ca30c"),
    "suruyor": ("Sürüyor", "◐", "#257de0"),
    "altyapi": ("Altyapı hazır", "◔", "#84b9f3"),
    "baslamadi": ("Başlamadı", "○", "#c9c8c2"),
}
OLCUT = {
    "saglandi": ("Sağlandı", "✓", "#0ca30c"),
    "on_olcum": ("Ön ölçüm var", "◐", "#257de0"),
    "olculmedi": ("Ölçülmedi", "○", "#c9c8c2"),
    "saglanmadi": ("Sağlanmadı", "✕", "#d03b3b"),
}
AYLAR = ["Oca", "Şub", "Mar", "Nis", "May", "Haz", "Tem", "Ağu", "Eyl", "Eki", "Kas", "Ara"]


def e(x) -> str:
    return html.escape(str(x), quote=True)


def check(doc: dict) -> list[str]:
    """Verideki hatalar (boşsa veri sağlam)."""
    errs = []
    p = doc.get("proje") or {}
    for k in ("baslik", "sure_ay", "guncelleme"):
        if p.get(k) in (None, ""):
            errs.append(f"proje.{k} eksik")
    for ip in doc.get("is_paketleri") or []:
        a = ip.get("aylar") or []
        if len(a) != 2 or not (1 <= a[0] <= a[1] <= int(p.get("sure_ay", 24))):
            errs.append(f"İP {ip.get('numara')}: aylar [ilk, son] olmalı ve proje süresinin içinde kalmalı")
        for g in ip.get("gorevler") or []:
            if g.get("durum") not in GOREV:
                errs.append(f"görev {g.get('numara')}: durum '{g.get('durum')}' geçersiz ({' | '.join(GOREV)})")
        for o in ip.get("olcutler") or []:
            if o.get("durum") not in OLCUT:
                errs.append(f"ölçüt {o.get('numara')}: durum '{o.get('durum')}' geçersiz ({' | '.join(OLCUT)})")
            if o.get("durum") in ("saglandi", "saglanmadi", "on_olcum") and not o.get("olculen"):
                errs.append(f"ölçüt {o.get('numara')}: durum '{o.get('durum')}' ama `olculen` boş")
        for x in ip.get("xtool_entegrasyon") or []:
            if x.get("durum") not in GOREV:
                errs.append(f"xtool {x.get('numara')}: durum '{x.get('durum')}' geçersiz ({' | '.join(GOREV)})")
    if not doc.get("is_paketleri"):
        errs.append("is_paketleri boş")
    for ip in doc.get("is_paketleri") or []:                 # YAML, tırnaksız `no` / `yes` / `on` yazılırsa onu doğru/yanlış sayar
        for x in [ip] + list(ip.get("gorevler") or []) + list(ip.get("olcutler") or []):
            if "numara" not in x or any(not isinstance(k, str) for k in x):
                errs.append(f"bir satırda `numara:` eksik ya da anahtar adı YAML tarafından yanlış okundu: {x}"[:160])
    return errs


def month_now(p: dict) -> float | None:
    """Projenin kaçıncı ayındayız (1 = ilk ay); başlangıç yoksa None."""
    b = p.get("baslangic")
    if not b:
        return None
    b = b if isinstance(b, dt.date) else dt.date.fromisoformat(str(b))
    g = p["guncelleme"] if isinstance(p["guncelleme"], dt.date) else dt.date.fromisoformat(str(p["guncelleme"]))
    return (g.year - b.year) * 12 + (g.month - b.month) + (g.day - b.day) / 30.0 + 1.0


def chip(table: dict, key: str) -> str:
    label, icon, colour = table[key]
    return f'<span class="chip"><span class="dot" style="background:{colour}">{icon}</span>{e(label)}</span>'


def segbar(counts: dict, table: dict) -> str:
    total = sum(counts.values()) or 1
    segs = "".join(f'<span class="seg" style="flex:{n};background:{table[k][2]}" title="{e(table[k][0])}: {n}"></span>'
                   for k, n in counts.items() if n)
    return f'<div class="segbar" role="img" aria-label="{e(", ".join(f"{table[k][0]} {n}" for k, n in counts.items()))}">{segs}</div>'


def counts_of(items: list, table: dict) -> dict:
    return {k: sum(1 for x in items if x["durum"] == k) for k in table}


def evidence(item: dict) -> str:
    ks = item.get("kanit") or []
    if not ks:
        return ""
    return '<div class="kanit">' + "".join(f"<code>{e(k)}</code>" for k in ks) + "</div>"


def render(doc: dict) -> str:
    p, ips = doc["proje"], doc["is_paketleri"]
    n_months = int(p["sure_ay"])
    now = month_now(p)
    g_all = [g for ip in ips for g in ip["gorevler"]]
    o_all = [o for ip in ips for o in ip["olcutler"]]
    gc, oc = counts_of(g_all, GOREV), counts_of(o_all, OLCUT)

    # ---- üst özet
    tiles = [
        ("Görev", f'{gc["tamam"]} / {len(g_all)}', "tamamlandı", f'{gc["suruyor"]} sürüyor · {gc["altyapi"]} altyapı hazır · {gc["baslamadi"]} başlamadı'),
        ("Başarı ölçütü", f'{oc["saglandi"]} / {len(o_all)}', "sağlandı", f'{oc["on_olcum"]} ön ölçüm · {oc["olculmedi"]} ölçülmedi' + (f' · {oc["saglanmadi"]} sağlanmadı' if oc["saglanmadi"] else "")),
        ("Takvim", f"{int(min(max(now, 1), n_months))}. ay" if now is not None else "—", f"/ {n_months} ay", "başlangıç tarihi girilmedi" if now is None else f"başlangıç {p['baslangic']}"),
    ]
    tiles_html = "".join(f'<div class="tile"><div class="t-label">{e(a)}</div><div class="t-value">{e(b)} <span>{e(c)}</span></div>'
                         f'<div class="t-sub">{e(d)}</div></div>' for a, b, c, d in tiles)

    # ---- iş paketi kartları
    cards = []
    for ip in ips:
        c, co = counts_of(ip["gorevler"], GOREV), counts_of(ip["olcutler"], OLCUT)
        parts = " · ".join(f"{GOREV[k][1]} {n} {GOREV[k][0].lower()}" for k, n in c.items() if n)
        cards.append(f'<a class="card" href="#ip{ip["numara"]}"><div class="c-no">İP {ip["numara"]} <span>ay {ip["aylar"][0]}–{ip["aylar"][1]}</span></div>'
                     f'<div class="c-name">{e(ip["ad"])}</div>{segbar(c, GOREV)}<div class="c-sub">{e(parts)}</div>'
                     f'<div class="c-sub">Ölçüt: {co["saglandi"]} / {len(ip["olcutler"])} sağlandı'
                     + (f', {co["on_olcum"]} ön ölçüm' if co["on_olcum"] else "") + "</div></a>")

    # ---- takvim
    head = "".join(f"<th>{m}</th>" for m in range(1, n_months + 1))
    rows = []
    for ip in ips:
        a, b = ip["aylar"]
        cells = "".join(f'<td class="{"on" if a <= m <= b else ""}{" first" if m == a else ""}{" last" if m == b else ""}"><i></i></td>'
                        for m in range(1, n_months + 1))
        rows.append(f'<tr><th class="g-name"><a href="#ip{ip["numara"]}">İP {ip["numara"]}</a></th>{cells}</tr>')
    today = ""
    if now is not None and 1 <= now <= n_months + 1:
        today = f'<div class="today" style="left:calc(var(--namew) + (100% - var(--namew)) * {(now - 1) / n_months:.4f})"><span>bugün</span></div>'
    cal_note = ("" if now is not None else
                '<p class="note">Başlangıç tarihi girilince (<code>proje.baslangic</code>) takvimde "bugün" çizgisi görünür.</p>')
    if now is not None and p.get("baslangic"):
        b = p["baslangic"] if isinstance(p["baslangic"], dt.date) else dt.date.fromisoformat(str(p["baslangic"]))
        labels = "".join(f"<th>{AYLAR[(b.month - 1 + i) % 12]}<br>{str(b.year + (b.month - 1 + i) // 12)[2:]}</th>" for i in range(n_months))
        head_dates = f'<tr class="dates"><th></th>{labels}</tr>'
    else:
        head_dates = ""
    gantt = (f'<div class="gantt-wrap"><table class="gantt"><thead><tr><th class="g-name">Ay</th>{head}</tr>{head_dates}</thead>'
             f'<tbody>{"".join(rows)}</tbody></table>{today}</div>{cal_note}')

    # ---- iş paketi ayrıntıları
    sections = []
    for ip in ips:
        g_rows = "".join(
            f'<tr><td class="no">{e(g["numara"])}</td><td><div class="ad">{e(g["ad"])}</div>'
            + (f'<div class="aciklama">{e(g["not"])}</div>' if g.get("not") else "") + evidence(g)
            + f'</td><td class="durum">{chip(GOREV, g["durum"])}' + (f'<div class="tarih">{e(g["tarih"])}</div>' if g.get("tarih") else "")
            + "</td></tr>" for g in ip["gorevler"])
        o_rows = "".join(
            f'<tr><td class="no">{e(o["numara"])}</td><td><div class="ad">{e(o["ad"])}</div>' + evidence(o)
            + f'</td><td class="hedef">{e(o["hedef"])}</td><td class="olculen">{e(o.get("olculen") or "—")}</td>'
            f'<td class="durum">{chip(OLCUT, o["durum"])}' + (f'<div class="tarih">{e(o["tarih"])}</div>' if o.get("tarih") else "")
            + "</td></tr>" for o in ip["olcutler"])
        xt_items = ip.get("xtool_entegrasyon") or []
        xt_html = ""
        if xt_items:
            xt_rows = "".join(
                f'<tr><td class="no">{e(x["numara"])}</td><td><div class="ad">{e(x["ad"])}</div>'
                + (f'<div class="aciklama">Kaynak: {e(x["kaynak"])}</div>' if x.get("kaynak") else "")
                + f'</td><td class="durum">{chip(GOREV, x["durum"])}</td></tr>'
                for x in xt_items
            )
            xt_html = (
                '<h3>xTool MetalFab &amp; Robotik Parça Toplama (Ön Başvuru Aşama 1–3 Entegrasyonu)</h3>'
                f'<table class="list"><thead><tr><th>No</th><th>Uygulama Adımı</th><th>Durum</th></tr></thead><tbody>{xt_rows}</tbody></table>'
            )
        sections.append(
            f'<section id="ip{ip["numara"]}"><h2><span class="ipno">İP {ip["numara"]}</span> {e(ip["ad"])}</h2>'
            f'<p class="meta">Ay {ip["aylar"][0]}–{ip["aylar"][1]} · {e(ip.get("kisiler", ""))}</p>'
            + (f'<p class="plan"><b>Uygulama planı'
               + (f' ({e(ip["plan_tarih"])})' if ip.get("plan_tarih") else "") + f':</b> {e(ip["plan"])}</p>' if ip.get("plan") else "") +
            f'<h3>Görevler</h3><table class="list"><thead><tr><th>No</th><th>Görev</th><th>Durum</th></tr></thead><tbody>{g_rows}</tbody></table>'
            + xt_html +
            f'<h3>Başarı ölçütleri</h3><table class="list"><thead><tr><th>No</th><th>Ölçüt</th><th>Hedef</th><th>Ölçülen</th><th>Durum</th></tr></thead>'
            f'<tbody>{o_rows}</tbody></table></section>')

    legend = ('<div class="legend"><div><b>Görev:</b> ' + " ".join(chip(GOREV, k) for k in GOREV) + "</div>"
              '<div><b>Ölçüt:</b> ' + " ".join(chip(OLCUT, k) for k in OLCUT) + "</div>"
              '<p class="note"><b>Altyapı hazır</b>: üzerine kurulacak çalışma elde; görevin projede istenen kısmı henüz başlamadı. '
              "<b>Ön ölçüm var</b>: elde bir sayı var ama ölçütün istediği protokolle ölçülmedi.</p></div>")
    draft = '<span class="draft">TASLAK</span>' if p.get("taslak") else ""
    return f"""<!DOCTYPE html>
<html lang="tr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>{e(p["baslik"])} - iş paketi ilerleme panosu</title>
<style>
:root {{ --surface:#fcfcfb; --ink:#0b0b0b; --ink2:#52514e; --muted:#898781; --line:#e1e0d9; --bar:#52514e; --namew:56px; }}
* {{ box-sizing:border-box; }}
body {{ margin:0; background:var(--surface); color:var(--ink); font:15px/1.45 -apple-system, "Segoe UI", Roboto, "Helvetica Neue", Arial, sans-serif; }}
main {{ max-width:1080px; margin:0 auto; padding:28px 24px 60px; }}
h1 {{ font-size:26px; margin:0 0 2px; }}
h2 {{ font-size:19px; margin:44px 0 2px; padding-top:14px; border-top:1px solid var(--line); }}
h3 {{ font-size:13px; text-transform:uppercase; letter-spacing:.06em; color:var(--ink2); margin:20px 0 6px; }}
a {{ color:inherit; text-decoration:none; }}
.sub, .meta {{ color:var(--ink2); margin:0; }}
.draft {{ font-size:12px; font-weight:700; letter-spacing:.08em; border:1.5px solid var(--ink); border-radius:4px; padding:1px 7px; margin-left:10px; vertical-align:middle; }}
.tiles {{ display:grid; grid-template-columns:repeat(3,1fr); gap:12px; margin:22px 0 14px; }}
.tile {{ border:1px solid var(--line); border-radius:8px; padding:12px 14px; }}
.t-label {{ font-size:12px; text-transform:uppercase; letter-spacing:.06em; color:var(--ink2); }}
.t-value {{ font-size:30px; font-weight:650; line-height:1.2; }}
.t-value span {{ font-size:14px; font-weight:400; color:var(--ink2); }}
.t-sub {{ font-size:13px; color:var(--ink2); }}
.cards {{ display:grid; grid-template-columns:repeat(5,1fr); gap:10px; }}
.card {{ border:1px solid var(--line); border-radius:8px; padding:10px 12px; display:block; }}
.card:hover {{ border-color:var(--muted); }}
.c-no {{ font-weight:700; }} .c-no span {{ font-weight:400; color:var(--ink2); font-size:13px; margin-left:4px; }}
.c-name {{ font-size:13px; min-height:5.8em; margin:2px 0 8px; }}
.c-sub {{ font-size:12px; color:var(--ink2); margin-top:5px; }}
.segbar {{ display:flex; gap:2px; height:10px; }}
.seg {{ border-radius:3px; min-width:6px; }}
.chip {{ display:inline-flex; align-items:center; gap:6px; white-space:nowrap; font-size:13px; }}
.dot {{ display:inline-flex; align-items:center; justify-content:center; width:18px; height:18px; border-radius:50%; color:#0b0b0b; font-size:11px; font-weight:700; }}
.gantt-wrap {{ position:relative; margin-top:8px; }}
table {{ border-collapse:collapse; width:100%; }}
.gantt th {{ font-weight:400; font-size:11px; color:var(--muted); padding:2px 0; text-align:center; }}
.gantt .g-name {{ width:var(--namew); text-align:left; font-size:13px; color:var(--ink); font-weight:600; }}
.gantt td {{ padding:5px 0; border-left:1px solid var(--line); }}
.gantt td i {{ display:block; height:12px; }}
.gantt td.on i {{ background:var(--bar); }}
.gantt td.first i {{ border-radius:4px 0 0 4px; margin-left:2px; }} .gantt td.last i {{ border-radius:0 4px 4px 0; margin-right:2px; }}
.gantt tr.dates th {{ font-size:10px; line-height:1.15; }}
.today {{ position:absolute; top:0; bottom:0; width:0; border-left:2px solid #d03b3b; }}
.today span {{ position:absolute; top:-16px; left:-18px; font-size:11px; color:var(--ink); background:var(--surface); padding:0 3px; }}
.list th {{ text-align:left; font-size:12px; font-weight:600; color:var(--ink2); border-bottom:1px solid var(--line); padding:4px 8px 4px 0; }}
.list td {{ vertical-align:top; padding:8px 12px 8px 0; border-bottom:1px solid var(--line); }}
.list td.no {{ width:46px; color:var(--ink2); font-variant-numeric:tabular-nums; }}
.list td.durum {{ width:150px; }} .list td.hedef {{ width:170px; }} .list td.olculen {{ width:270px; font-size:13px; }}
.ad {{ font-weight:550; }} .aciklama {{ color:var(--ink2); font-size:13px; margin-top:2px; }}
.kanit {{ margin-top:4px; display:flex; flex-wrap:wrap; gap:4px 10px; }}
code {{ font:11px/1.3 ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; color:var(--muted); word-break:break-all; }}
.tarih {{ font-size:11px; color:var(--muted); margin-top:3px; }}
.ipno {{ display:inline-block; border:1.5px solid var(--ink); border-radius:4px; padding:0 6px; font-size:14px; margin-right:6px; vertical-align:2px; }}
.legend {{ margin-top:18px; display:grid; gap:6px; font-size:13px; }} .legend .chip {{ margin-right:12px; }}
.plan {{ margin:8px 0 0; padding:8px 12px; border-left:3px solid var(--ink2); background:#f4f3ef; font-size:14px; }}
.note {{ font-size:12px; color:var(--ink2); margin:6px 0 0; }}
footer {{ margin-top:40px; font-size:12px; color:var(--muted); border-top:1px solid var(--line); padding-top:10px; }}
@media (max-width:860px) {{ .cards {{ grid-template-columns:repeat(2,1fr); }} .tiles {{ grid-template-columns:1fr; }} .c-name {{ min-height:0; }} }}
@media print {{ main {{ padding:0; max-width:none; }} section {{ break-inside:avoid; }} .card:hover {{ border-color:var(--line); }}
  * {{ -webkit-print-color-adjust:exact; print-color-adjust:exact; }} }}
</style></head><body><main>
<h1>{e(p["baslik"])}{draft}</h1>
<p class="sub">İş paketi ilerleme panosu · {e(p.get("program", ""))} · Yürütücü: {e(p.get("yurutucu", ""))} · {e(p.get("birim", ""))}</p>
<p class="sub">Güncelleme: {e(p["guncelleme"])}</p>
<div class="tiles">{tiles_html}</div>
<div class="cards">{"".join(cards)}</div>
{legend}
<h2>Takvim</h2>
<p class="meta">Başvuru formundaki çalışma takvimi (bölüm 6.1).</p>
{gantt}
{"".join(sections)}
<footer>Kaynak: kabul edilen başvuru formu (bölüm 6.1 ve 6.2). Bu sayfa <code>adep_ilerleme.yaml</code> dosyasından <code>build_panel.py</code> ile üretilir.</footer>
</main></body></html>
"""


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", default=str(HERE / "adep_ilerleme.yaml"))
    ap.add_argument("--out", default=str(HERE / "adep_ilerleme.html"))
    ap.add_argument("--check", action="store_true", help="yalnızca veriyi denetle")
    args = ap.parse_args()
    doc = yaml.safe_load(Path(args.data).read_text(encoding="utf-8"))
    errs = check(doc)
    if errs:
        print("VERİ HATASI:\n  " + "\n  ".join(errs))
        return 1
    for ip in doc["is_paketleri"]:
        c, co = counts_of(ip["gorevler"], GOREV), counts_of(ip["olcutler"], OLCUT)
        print(f'İP {ip["numara"]}: görev ' + ", ".join(f"{n} {GOREV[k][0].lower()}" for k, n in c.items() if n)
              + f' | ölçüt {co["saglandi"]}/{len(ip["olcutler"])} sağlandı, {co["on_olcum"]} ön ölçüm')
    if args.check:
        return 0
    Path(args.out).write_text(render(doc), encoding="utf-8")
    print(f"yazıldı: {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
