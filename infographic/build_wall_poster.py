#!/usr/bin/env python3
"""ADEP 2026 Duvar Panosu (Kronolojik Grafik Yol Haritası & Post-it/Sticker Panosu).

Kullanım:
    python3 infographic/build_wall_poster.py              # PNG (A1 oran), PDF (A1) ve HTML üretir
    python3 infographic/build_wall_poster.py --clean      # Mevcut durum etiketleri olmadan boş sticker panosu üretir

Girdi:
    infographic/adep_ilerleme.yaml
    infographic/assets/stage*.jpg

Çıktı:
    infographic/adep_duvar_panosu.png   (4960 x 3508 px — ISO A1/A2/A3 yatay baskıya hazır)
    infographic/adep_duvar_panosu.pdf   (841 x 594 mm A1 yatay baskı PDF'i)
    infographic/adep_duvar_panosu.html  (Tek dosya tarayıcı/baskı görünümü)
"""
from __future__ import annotations

import argparse
import base64
import datetime as dt
import html
import math
import sys
from pathlib import Path

import yaml
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
ASSETS = HERE / "assets"
FONT_DIR = Path("/usr/share/fonts/truetype/lato")

# ISO A-serisi yatay tuval (A1 = 841 x 594 mm @ 150 DPI -> 4966 x 3508; 4960 x 3508 temiz tam oran)
W, H = 4960, 3508

# Renk paleti
BG_CANVAS = (242, 245, 249)
DOT_GRID = (223, 229, 238)
NAVY_DARK = (14, 30, 52)
NAVY_MID = (23, 46, 76)
WHITE = (255, 255, 255)
INK = (15, 23, 42)
INK_SOFT = (71, 85, 105)
INK_MUTED = (115, 130, 150)
BORDER = (210, 218, 229)
CARD_TINT = (248, 250, 252)

# Aşama renkleri
C_S1 = (13, 124, 122)    # Teal - İP 1
C_S2A = (29, 94, 196)    # Royal Blue - İP 2A (Kalem doğrulama)
C_S2B = (204, 102, 12)   # Amber/Orange - İP 2B (xTool MetalFab + Transfer)
C_S3 = (91, 63, 168)     # Indigo - İP 3
C_S4 = (184, 51, 51)     # Crimson - İP 4
C_S5 = (44, 62, 80)      # Slate - İP 5

# Durum renkleri (fiziksel sticker renk kodu)
STATUS_META = {
    "tamam": ("Tamamlandı", (22, 163, 74)),
    "suruyor": ("Sürüyor", (37, 99, 235)),
    "altyapi": ("Altyapı", (56, 189, 248)),
    "baslamadi": ("Başlamadı", (203, 213, 225)),
    "saglandi": ("Sağlandı", (22, 163, 74)),
    "on_olcum": ("Ön ölçüm", (37, 99, 235)),
    "olculmedi": ("Ölçülmedi", (203, 213, 225)),
    "saglanmadi": ("Risk/Rev.", (239, 68, 68)),
}

AYLAR_TR = ["Oca", "Şub", "Mar", "Nis", "May", "Haz", "Tem", "Ağu", "Eyl", "Eki", "Kas", "Ara"]


def load_font(weight: str, size: int) -> ImageFont.FreeTypeFont:
    mapping = {
        "regular": "Lato-Regular.ttf",
        "medium": "Lato-Medium.ttf",
        "semibold": "Lato-Semibold.ttf",
        "bold": "Lato-Bold.ttf",
        "heavy": "Lato-Heavy.ttf",
        "black": "Lato-Black.ttf",
        "italic": "Lato-Italic.ttf",
    }
    p = FONT_DIR / mapping[weight]
    if not p.exists():
        p = Path("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf" if weight in ("bold", "heavy", "black", "semibold") else "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
    return ImageFont.truetype(str(p), size=size)


class Fonts:
    def __init__(self) -> None:
        self._cache: dict[tuple[str, int], ImageFont.FreeTypeFont] = {}

    def get(self, weight: str, size: int) -> ImageFont.FreeTypeFont:
        k = (weight, size)
        if k not in self._cache:
            self._cache[k] = load_font(weight, size)
        return self._cache[k]


F = Fonts()


def lighten(rgb: tuple[int, int, int], factor: float) -> tuple[int, int, int]:
    """factor=0 -> original, factor=1 -> white."""
    return tuple(int(c + (255 - c) * factor) for c in rgb)


def text_size(draw: ImageDraw.ImageDraw, txt: str, font: ImageFont.FreeTypeFont) -> tuple[int, int]:
    bb = draw.textbbox((0, 0), txt, font=font)
    return bb[2] - bb[0], bb[3] - bb[1]


def wrap_text(draw: ImageDraw.ImageDraw, txt: str, font: ImageFont.FreeTypeFont, max_w: int, max_lines: int = 3) -> list[str]:
    words = txt.split()
    lines: list[str] = []
    cur = ""
    for w in words:
        cand = f"{cur} {w}".strip()
        cw, _ = text_size(draw, cand, font)
        if cw <= max_w or not cur:
            cur = cand
        else:
            lines.append(cur)
            cur = w
            if len(lines) == max_lines - 1:
                break
    if cur:
        # Kalan kelimeleri ekle (son satır taşarsa kısalt)
        consumed = sum(len(l.split()) for l in lines)
        rem = " ".join(words[consumed:])
        if rem:
            rw, _ = text_size(draw, rem, font)
            if rw <= max_w:
                lines.append(rem)
            else:
                # Kısalt
                parts = rem.split()
                s = ""
                for pw in parts:
                    cand = f"{s} {pw}".strip()
                    if text_size(draw, cand + "…", font)[0] <= max_w:
                        s = cand
                    else:
                        break
                lines.append((s or rem[:20]) + "…")
    return lines[:max_lines]


def draw_dashed_rect(
    draw: ImageDraw.ImageDraw,
    box: tuple[int, int, int, int],
    outline: tuple[int, int, int],
    fill: tuple[int, int, int] | None = None,
    width: int = 3,
    dash: int = 14,
    gap: int = 10,
    radius: int = 14,
) -> None:
    x0, y0, x1, y1 = box
    if fill is not None:
        draw.rounded_rectangle(box, radius=radius, fill=fill)
    # Üst ve alt kesikli çizgiler
    for y in (y0, y1):
        x = x0 + radius
        while x < x1 - radius:
            draw.line([(x, y), (min(x + dash, x1 - radius), y)], fill=outline, width=width)
            x += dash + gap
    # Sol ve sağ kesikli çizgiler
    for x in (x0, x1):
        y = y0 + radius
        while y < y1 - radius:
            draw.line([(x, y), (x, min(y + dash, y1 - radius))], fill=outline, width=width)
            y += dash + gap
    # Köşe yayları
    r2 = radius * 2
    draw.arc([x0, y0, x0 + r2, y0 + r2], 180, 270, fill=outline, width=width)
    draw.arc([x1 - r2, y0, x1, y0 + r2], 270, 360, fill=outline, width=width)
    draw.arc([x0, y1 - r2, x0 + r2, y1], 90, 180, fill=outline, width=width)
    draw.arc([x1 - r2, y1 - r2, x1, y1], 0, 90, fill=outline, width=width)


def draw_dashed_line(
    draw: ImageDraw.ImageDraw,
    p0: tuple[int, int],
    p1: tuple[int, int],
    fill: tuple[int, int, int],
    width: int = 3,
    dash: int = 12,
    gap: int = 8,
) -> None:
    x0, y0 = p0
    x1, y1 = p1
    dist = math.hypot(x1 - x0, y1 - y0)
    if dist < 1:
        return
    ux, uy = (x1 - x0) / dist, (y1 - y0) / dist
    d = 0.0
    while d < dist:
        d2 = min(d + dash, dist)
        draw.line(
            [(x0 + ux * d, y0 + uy * d), (x0 + ux * d2, y0 + uy * d2)],
            fill=fill,
            width=width,
        )
        d += dash + gap


def draw_arrow(
    draw: ImageDraw.ImageDraw,
    p0: tuple[int, int],
    p1: tuple[int, int],
    fill: tuple[int, int, int],
    width: int = 6,
    head_len: int = 20,
    head_w: int = 13,
    dashed: bool = False,
) -> None:
    x0, y0 = p0
    x1, y1 = p1
    dist = math.hypot(x1 - x0, y1 - y0)
    if dist < 1:
        return
    ux, uy = (x1 - x0) / dist, (y1 - y0) / dist
    px, py = -uy, ux
    bx, by = x1 - ux * head_len, y1 - uy * head_len
    if dashed:
        draw_dashed_line(draw, (x0, y0), (int(bx), int(by)), fill=fill, width=width, dash=10, gap=7)
    else:
        draw.line([(x0, y0), (bx, by)], fill=fill, width=width)
    tri = [
        (x1, y1),
        (bx + px * head_w, by + py * head_w),
        (bx - px * head_w, by - py * head_w),
    ]
    draw.polygon(tri, fill=fill)


def draw_sticker_target(
    draw: ImageDraw.ImageDraw,
    cx: int,
    cy: int,
    r: int,
    accent: tuple[int, int, int],
    status: str | None = None,
    clean: bool = False,
    label: str | None = None,
) -> None:
    """Fiziksel yuvarlak sticker yapıştırma hedefi."""
    # Dış hafif halka (mevcut durum varsa ince renkli çerçeve)
    ring_col = (148, 163, 184)
    inner_fill = WHITE
    ring_w = 3
    if not clean and status in ("suruyor", "on_olcum"):
        ring_col = STATUS_META[status][1]
        inner_fill = lighten(ring_col, 0.90)
        ring_w = 4
    elif not clean and status == "altyapi":
        ring_col = STATUS_META[status][1]
        inner_fill = lighten(ring_col, 0.92)
        ring_w = 4
    elif not clean and status in ("tamam", "saglandi"):
        ring_col = STATUS_META[status][1]
        inner_fill = lighten(ring_col, 0.82)
        ring_w = 4

    draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=inner_fill, outline=ring_col, width=ring_w)
    # İç ince kesikli kılavuz çemberi (sticker ortalama rehberi)
    ir = max(4, r - 6)
    for deg in range(0, 360, 30):
        draw.arc([cx - ir, cy - ir, cx + ir, cy + ir], deg, deg + 16, fill=lighten(ring_col, 0.45), width=2)
    if label:
        f = F.get("black", max(12, int(r * 0.48)))
        tw, th = text_size(draw, label, f)
        draw.text((cx - tw // 2, cy - th // 2 - 2), label, font=f, fill=INK_SOFT)


def draw_pill(
    draw: ImageDraw.ImageDraw,
    x: int,
    y: int,
    txt: str,
    bg: tuple[int, int, int],
    fg: tuple[int, int, int],
    font: ImageFont.FreeTypeFont,
    pad_x: int = 12,
    pad_y: int = 5,
    outline: tuple[int, int, int] | None = None,
    radius: int = 999,
) -> int:
    tw, th = text_size(draw, txt, font)
    bw = tw + pad_x * 2
    bh = th + pad_y * 2 + 2
    r = min(radius, bh // 2)
    draw.rounded_rectangle([x, y, x + bw, y + bh], radius=r, fill=bg, outline=outline, width=2 if outline else 0)
    draw.text((x + pad_x, y + pad_y - 1), txt, font=font, fill=fg)
    return bw


def draw_postit_zone(
    draw: ImageDraw.ImageDraw,
    box: tuple[int, int, int, int],
    title: str,
    subtitle: str,
    accent: tuple[int, int, int],
) -> None:
    x0, y0, x1, y1 = box
    bg = (255, 253, 242)
    border_c = (212, 167, 44)
    draw_dashed_rect(draw, box, outline=border_c, fill=bg, width=3, dash=14, gap=9, radius=14)
    # Sağ alt köşede küçük katlanmış post-it ikonu
    fold = 26
    draw.polygon([(x1 - fold, y1), (x1, y1 - fold), (x1, y1)], fill=BG_CANVAS)
    draw.polygon([(x1 - fold, y1), (x1 - fold, y1 - fold), (x1, y1 - fold)], fill=(246, 224, 145), outline=border_c)
    # Üst sol başlık
    f_t = F.get("black", 18)
    f_s = F.get("medium", 16)
    draw.rounded_rectangle([x0 + 14, y0 + 12, x0 + 26, y0 + 34], radius=3, fill=accent)
    draw.text((x0 + 34, y0 + 11), title, font=f_t, fill=(138, 98, 12))
    draw.text((x0 + 34, y0 + 36), subtitle, font=f_s, fill=(166, 134, 60))
    # Post-it hizalama köşe işaretleri (orta alanda)
    cx = (x0 + x1) // 2
    cy = (y0 + 62 + y1 - 12) // 2
    mark = 12
    col_m = (232, 212, 152)
    draw.line([(cx - mark, cy), (cx + mark, cy)], fill=col_m, width=2)
    draw.line([(cx, cy - mark), (cx, cy + mark)], fill=col_m, width=2)


def paste_illustration(canvas: Image.Image, img_path: Path, box: tuple[int, int, int, int], pad: int = 8) -> None:
    x0, y0, x1, y1 = box
    bw, bh = (x1 - x0) - 2 * pad, (y1 - y0) - 2 * pad
    im = Image.open(img_path).convert("RGB")
    iw, ih = im.size
    scale = min(bw / iw, bh / ih)
    nw, nh = int(iw * scale), int(ih * scale)
    im = im.resize((nw, nh), Image.Resampling.LANCZOS)
    ox = x0 + pad + (bw - nw) // 2
    oy = y0 + pad + (bh - nh) // 2
    canvas.paste(im, (ox, oy))


def short_task_text(num: str, raw: str) -> str:
    """Duvar panosu okunabilirliği için öz ama eksiksiz görev başlıkları."""
    overrides = {
        "1.1": "Modüler fiziksel hücre (kum tabla, filtreli kamera, kablaj) CAD & kurulum",
        "1.2": "NVIDIA Isaac Sim / Gazebo dijital ikiz simülasyon ortamı",
        "1.3": "RGB-D iyileştirme, levha yüzey algılama & segmentasyon (SAM + YOLO)",
        "1.4": "Kinematik kısıtlı & sezgisel optimizasyon tabanlı 2B nesting algoritması",
        "1.5": "Görü temelli dinamik güvenlik (ISO 15066) & Acil Bypass takip sistemi",
        "2.1": "ROS 2 asenkron görev dağıtıcı & 4 fazlı eylem sunucusu mimarisi",
        "2.2": "Kartezyen yörünge planlama, trapezoidal hız profili & admitans kontrolü",
        "2.3": "Endüstriyel projeksiyon ile sac üzeri görsel doğrulama arayüzü",
        "2.4": "Robot ucunda kalem/marker ile tahribatsız algoritma doğrulama & metrikler",
        "2.M1": "xTool MetalFab CNC'de nesting & gerçek fiber lazer kesim parametreleri",
        "2.M2": "Makine API erişimi/modifikasyonu: dahili eyleyici ile kamera kontrolü",
        "2.M3": "Kesim sonrası kapak açma & UR5e robotla kesilmiş parçaları toplama",
        "2.M4": "Toplanan kesilmiş parçaların kaynak/operatör alanına güvenli aktarımı",
        "3.1": "Çoklu-görüş veri birleştirme, SAM/FoundationPose & ICP çapraz doğrulama",
        "3.2": "Dinamik kaynak hattı tespiti (radius-PCA) & termal punta optimizasyonu",
        "3.3": "Çarpışmasız yaklaşım & sözsüz (el jesti / donanım) operatör komut arayüzü",
        "3.4": "Torç ulaşılabilirlik denetimi & operatöre 'parçayı çevir' yönlendirmesi",
        "4.1": "Dinamik kaynak yönü & kontakt lazer torç oryantasyonu planlaması",
        "4.2.1": "Kademe 1: Tahribatsız kaynak yörüngesi takibi (sıfır risk doğrulama)",
        "4.2.2": "Kademe 2: Sabitlenmiş / dayamalı parçalarda otonom lazer kaynak",
        "4.2.3": "Kademe 3: Operatör destekli parçalarda işbirlikçi pHRI lazer kaynak",
        "4.3": "Kuvvet geri beslemeli tel takılması algılama & özgün kurtarma manevrası",
        "5.1": "Entegrasyon yönetimi, ROS 2 arayüz kontrolü & düzenli entegrasyon koşumları",
        "5.2": "Kameradan robota birikmiş hata yayılımı (error budget) analizi",
        "5.3": "Toplam çevrim süresi & ilk-geçiş başarımı (first-pass yield) ölçümü",
        "5.4": "Simülasyon-gerçek (sim-to-real) yörünge & temas tutarlılık analizi",
        "5.5": "Uçtan uca İSG (ISO/TS 15066) güvenlik zinciri tepki doğrulaması",
        "5.6": "Ölçüm-güdümlü kapalı döngü iyileştirme turlarının yürütülmesi",
        "5.7": "Teknik dokümantasyon, açık erişim & yeniden üretilebilirlik paketi",
    }
    return overrides.get(num, raw)


def short_kpi(num: str, raw_ad: str, hedef: str) -> tuple[str, str]:
    overrides = {
        "1.1": ("Hücre kurulum & sim. haberleşmesi", "Kurulum tamam"),
        "1.2": ("Parlamalı yüzey segmentasyonu", "mAP > %80 · F1 > %80"),
        "1.3": ("Kinematik kısıtlı nesting yoğunluğu", "≥ %75"),
        "1.4": ("İSG Acil Bypass tepki süresi", "< 250 ms"),
        "2.1": ("Kalemle çizilen yörünge sapması", "RMSE < 4 mm · Max < 10"),
        "2.2": ("Köşelerde hız profili aşımı", "Overshoot < %5"),
        "2.3": ("Admitans temas algılama & duruş", "< 5 N"),
        "2.4": ("Projeksiyon sac hizalama hatası", "< 4,0 mm"),
        "3.1": ("Kaba tahmin + ICP nokta eşleşmesi", "Fit > %85 · RMSE < 4 mm"),
        "3.2": ("Tespit edilen kaynak hattı sapması", "RMSE < 4,5 mm"),
        "3.3": ("Punta yaklaşım vektör farkı", "< 4 mm · < 5,0°"),
        "3.4": ("Sözsüz operatör arayüzü tanıma", "< 250 ms · TP > %90"),
        "4.1": ("Termal sıra ile açısal bozulma", "< 4,5°"),
        "4.2": ("Tel takılma aşımı & kurtarma", "Aşım < %15 · < 10 sn"),
        "4.3": ("Temas altında X-Y yörünge takibi", "Sapma < 5,0 mm"),
        "5.1": ("Uçtan uca kaynak hattı (20 çevrim)", "RMSE < 5,00 mm"),
        "5.2": ("Toplam çevrim verimliliği (ROS 2 log)", "Kıyaslanabilir rapor"),
        "5.3": ("İlk geçiş başarımı (20 tam çevrim)", "FPY ≥ %70"),
        "5.4": ("Sim-to-Real yörünge tutarlılığı", "Fark < 3,0 mm"),
        "5.5": ("İSG güvenlik zinciri uçtan uca gecikme", "< 200 ms"),
        "5.6": ("Ölçüm-güdümlü iyileştirme turu", "≥ 2 alt modül (1/2 ön)"),
        "5.7": ("AYBÜ ekibince bağımsız deney tekrarı", "≥ 1 deney"),
    }
    return overrides.get(num, (raw_ad, hedef))


def render_poster(doc: dict, clean: bool = False) -> Image.Image:
    p = doc["proje"]
    ips = {ip["numara"]: ip for ip in doc["is_paketleri"]}

    img = Image.new("RGB", (W, H), BG_CANVAS)
    draw = ImageDraw.Draw(img)

    # Hafif mühendislik nokta ızgarası
    for gx in range(40, W, 44):
        for gy in range(280, H - 60, 44):
            draw.ellipse([gx - 1, gy - 1, gx + 1, gy + 1], fill=DOT_GRID)

    # =========================================================================
    # BAND 1: ÜST BAŞLIK BANDI (y: 0 .. 265)
    # =========================================================================
    draw.rectangle([0, 0, W, 257], fill=NAVY_DARK)
    # İnce dekoratif blueprint çizgileri (sağ arka planda hafif)
    for lx in range(0, W, 160):
        draw.line([(lx, 0), (lx, 257)], fill=(20, 40, 68), width=1)
    # 5 renkli alt şerit
    seg_cols = [C_S1, C_S2A, C_S2B, C_S3, C_S4]
    seg_w = W // 5
    for idx, col in enumerate(seg_cols):
        draw.rectangle([idx * seg_w, 257, (idx + 1) * seg_w if idx < 4 else W, 266], fill=col)

    # Sol üst etiket + başlık
    draw_pill(
        draw, 64, 24,
        "ODTÜ ROMER  ×  AYBÜ  ·  ADEP 2026 (KABUL EDİLEN 2. AŞAMA)  ·  24 AY  ·  BÜYÜK ÖLÇEK",
        bg=(23, 55, 88), fg=(125, 211, 252), font=F.get("black", 21), pad_x=18, pad_y=6, outline=(56, 114, 166),
    )
    draw.text(
        (64, 72),
        "İNSAN-ROBOT İŞBİRLİKÇİ ÜRETİM — PROJE YOL HARİTASI VE DUVAR PANOSU",
        font=F.get("black", 55), fill=WHITE,
    )
    draw.text(
        (64, 146),
        f"Yürütücü: {p.get('yurutucu', '')} ({p.get('birim', '')})  ·  Ekip: Çağdaş Güven, Eren Türkmen, Dr. Öğr. Üyesi Tolga Özaslan (AYBÜ)",
        font=F.get("medium", 26), fill=(203, 213, 225),
    )
    draw_pill(
        draw, 64, 194,
        "REVİZE İP 2  |  Robot ucunda kalem/marker ile algoritma doğrulama & metrik  ·  Gerçek nesting & kesim: xTool MetalFab CNC + API + Robotla parça toplama (Ön Başvuru Aşama 1–3)",
        bg=(58, 41, 14), fg=(253, 224, 71), font=F.get("bold", 21), pad_x=16, pad_y=6, outline=(180, 120, 24),
    )

    # Sağ üst: Fiziksel Sticker & Post-it Kılavuzu
    lx0, ly0, lx1, ly1 = 3300, 22, 4896, 236
    draw.rounded_rectangle([lx0, ly0, lx1, ly1], radius=18, fill=NAVY_MID, outline=(54, 84, 120), width=2)
    draw.text((lx0 + 24, ly0 + 14), "FİZİKSEL TAKİP KILAVUZU  (STİCKER & POST-İT RENK KODU)", font=F.get("black", 21), fill=(147, 197, 253))

    legend_items = [
        ((22, 163, 74), "Tamamlandı / Ölçüt Sağlandı"),
        ((37, 99, 235), "Sürüyor / Ön Ölçüm Var"),
        ((56, 189, 248), "Altyapı Hazır"),
        ((245, 158, 11), "xTool / Revize Adım"),
        ((239, 68, 68), "Engel / Risk (B Planı)"),
        ((253, 224, 71), "Post-it: Tarih + Ölçüm + Not"),
    ]
    for i, (col, lbl) in enumerate(legend_items):
        col_i = i % 3
        row_i = i // 3
        ix = lx0 + 28 + col_i * 518
        iy = ly0 + 62 + row_i * 70
        if i < 5:
            draw.ellipse([ix, iy + 6, ix + 34, iy + 40], fill=col, outline=WHITE, width=2)
        else:
            # Post-it kare simgesi
            draw.rounded_rectangle([ix, iy + 6, ix + 34, iy + 40], radius=4, fill=col, outline=(180, 140, 20), width=2)
            draw.polygon([(ix + 24, iy + 40), (ix + 34, iy + 30), (ix + 34, iy + 40)], fill=NAVY_MID)
        draw.text((ix + 46, iy + 9), lbl, font=F.get("semibold", 22), fill=(241, 245, 249))

    # =========================================================================
    # BAND 2: 24 AYLIK KRONOLOJİK ÇALIŞMA TAKVİMİ (y: 284 .. 572)
    # =========================================================================
    tx0, ty0, tx1, ty1 = 60, 284, W - 60, 574
    draw.rounded_rectangle([tx0, ty0, tx1, ty1], radius=18, fill=WHITE, outline=BORDER, width=2)

    draw.text((tx0 + 26, ty0 + 14), "KRONOLOJİK ÇALIŞMA TAKVİMİ (24 AY · KASIM 2026 – EKİM 2028)", font=F.get("black", 24), fill=NAVY_DARK)
    draw.text((tx0 + 1090, ty0 + 17), "Kabul edilen ADEP 2. Aşama takvimi (Bölüm 6.1) — Her iş paketi bitiminde sağdaki daireye onay sticker'ı yapıştırın", font=F.get("medium", 20), fill=INK_SOFT)
    draw_pill(
        draw, tx1 - 585, ty0 + 12,
        "› 'BUGÜN' İŞARETÇİSİNİ HER AY BU EKSENDE KAYDIRIN",
        bg=(254, 242, 242), fg=(185, 28, 28), font=F.get("bold", 18), pad_x=14, pad_y=5, outline=(252, 165, 165),
    )

    gx0, gx1 = tx0 + 620, tx1 - 80
    n_months = int(p.get("sure_ay", 24))
    col_w = (gx1 - gx0) / n_months
    start_dt = p.get("baslangic", dt.date(2026, 11, 17))
    if not isinstance(start_dt, dt.date):
        start_dt = dt.date.fromisoformat(str(start_dt))

    # Ay sütun başlıkları & çeyrek çizgileri
    gy_head = ty0 + 54
    gy_rows = ty0 + 106
    row_h = 35

    # Yıl arka plan bantları
    draw.rectangle([gx0, gy_head, gx0 + 12 * col_w, gy_rows + 5 * row_h], fill=(250, 252, 255))
    draw.rectangle([gx0 + 12 * col_w, gy_head, gx1, gy_rows + 5 * row_h], fill=(246, 249, 252))

    for m in range(n_months):
        mx = int(gx0 + m * col_w)
        mx_next = int(gx0 + (m + 1) * col_w)
        line_c = (180, 192, 208) if m % 3 == 0 else (228, 234, 242)
        line_w = 2 if m % 3 == 0 else 1
        draw.line([(mx, gy_head), (mx, gy_rows + 5 * row_h)], fill=line_c, width=line_w)
        mo_num = m + 1
        cal_m = (start_dt.month - 1 + m) % 12
        cal_y = str(start_dt.year + (start_dt.month - 1 + m) // 12)[2:]
        s_top = f"A{mo_num}"
        s_bot = f"{AYLAR_TR[cal_m]}'{cal_y}"
        tw1, _ = text_size(draw, s_top, F.get("black", 18))
        tw2, _ = text_size(draw, s_bot, F.get("medium", 15))
        cx = (mx + mx_next) // 2
        draw.text((cx - tw1 // 2, gy_head + 3), s_top, font=F.get("black", 18), fill=NAVY_DARK)
        draw.text((cx - tw2 // 2, gy_head + 25), s_bot, font=F.get("medium", 15), fill=INK_MUTED)
    draw.line([(gx1, gy_head), (gx1, gy_rows + 5 * row_h)], fill=(180, 192, 208), width=2)
    draw.line([(tx0 + 24, gy_rows - 2), (gx1, gy_rows - 2)], fill=BORDER, width=2)

    gantt_rows = [
        ("İP 1 · Algılama, Simülasyon & Nesting", 1, 8, C_S1, None, "M1: Hücre & Nesting"),
        ("İP 2 · Kalem Doğrulama + xTool Kesim/Transfer", 3, 12, C_S2A, C_S2B, "M2: Kalem + xTool API"),
        ("İP 3 · Parça Lokalizasyonu & Punta İcrası", 9, 18, C_S3, None, "M3: Çoklu-Görüş & Punta"),
        ("İP 4 · İnsan-Robot İşbirlikçi Kaynak (pHRI)", 13, 24, C_S4, None, "M4: İşbirlikçi Kaynak"),
        ("İP 5 · Entegrasyon, Doğrulama & İyileştirme", 1, 24, C_S5, None, "M5: 20 Çevrim & AYBÜ"),
    ]
    for idx, (label, a, b, col1, col2, mlabel) in enumerate(gantt_rows):
        ry = gy_rows + idx * row_h
        if idx > 0:
            draw.line([(tx0 + 24, ry), (gx1, ry)], fill=(236, 240, 246), width=1)
        # Sol etiket
        draw.rounded_rectangle([tx0 + 26, ry + 7, tx0 + 38, ry + row_h - 7], radius=3, fill=col1)
        draw.text((tx0 + 48, ry + 6), label, font=F.get("bold", 20), fill=INK)
        # Gantt çubuğu
        bx0 = int(gx0 + (a - 1) * col_w) + 4
        bx1 = int(gx0 + b * col_w) - 4
        by0, by1 = ry + 6, ry + row_h - 6
        if col2 is None:
            draw.rounded_rectangle([bx0, by0, bx1, by1], radius=9, fill=col1)
            bar_txt = f"Ay {a}–{b}  ·  {mlabel}"
            draw.text((bx0 + 14, by0 + 1), bar_txt, font=F.get("bold", 16), fill=WHITE)
        else:
            # İP 2 çift hat: sol yarı mavi (kalem doğrulama), sağ yarı turuncu (xTool + transfer) -> metin tam okunaklı!
            mid_x = (bx0 + bx1) // 2
            draw.rounded_rectangle([bx0, by0, bx1, by1], radius=9, fill=col2)
            draw.rounded_rectangle([bx0, by0, mid_x + 12, by1], radius=9, fill=col1)
            draw.rectangle([mid_x, by0, mid_x + 12, by1], fill=col1)
            draw.line([(mid_x + 12, by0 + 1), (mid_x + 12, by1 - 1)], fill=WHITE, width=3)
            draw.text((bx0 + 14, by0 + 1), "Ay 3–12  ·  2A: Robot Kalem/Marker", font=F.get("bold", 16), fill=WHITE)
            draw.text((mid_x + 24, by0 + 1), "2B: xTool CNC + API + Parça Toplama", font=F.get("bold", 16), fill=WHITE)
        # Sağ uçta kilometre taşı sticker hedefi
        draw_sticker_target(draw, gx1 + 36, ry + row_h // 2, 14, col1, clean=True)

    # Başlangıç / Aralık '26 referans çizgisi (Ay 2)
    cur_dt = p.get("guncelleme", dt.date(2026, 12, 16))
    if not isinstance(cur_dt, dt.date):
        cur_dt = dt.date.fromisoformat(str(cur_dt))
    now_m = (cur_dt.year - start_dt.year) * 12 + (cur_dt.month - start_dt.month) + (cur_dt.day - start_dt.day) / 30.0
    if 0 <= now_m <= n_months:
        nx = int(gx0 + now_m * col_w)
        draw_dashed_line(draw, (nx, gy_head), (nx, gy_rows + 5 * row_h + 4), fill=(220, 38, 38), width=3, dash=8, gap=5)
        draw.polygon([(nx, gy_head - 2), (nx - 8, gy_head - 13), (nx + 8, gy_head - 13)], fill=(220, 38, 38))

    # =========================================================================
    # BAND 3: KRONOLOJİK AKIŞ BAĞLANTI ŞERİDİ (y: 590 .. 654)
    # =========================================================================
    n_cols = 5
    gap = 34
    card_w = (W - 120 - (n_cols - 1) * gap) // n_cols  # 940 px
    col_xs = [60 + i * (card_w + gap) for i in range(n_cols)]
    col_cxs = [x + card_w // 2 for x in col_xs]

    ribbon_y = 622
    # Aşama 1 -> Aşama 2A & 2B dallanma çizgisi + Aşama 2A/2B -> Aşama 3 -> Aşama 4
    draw.line([(col_cxs[0], ribbon_y), (col_cxs[4], ribbon_y)], fill=(180, 194, 212), width=5)
    flow_steps = [
        (0, "1. ALGILAMA & NESTİNG", C_S1),
        (1, "2A. KALEMLE DOĞRULAMA", C_S2A),
        (2, "2B. xTOOL KESİM & TRANSFER", C_S2B),
        (3, "3. LOKALİZASYON & PUNTA", C_S3),
        (4, "4. İŞBİRLİKÇİ KAYNAK", C_S4),
    ]
    for idx, txt, col in flow_steps:
        cx = col_cxs[idx]
        f = F.get("black", 20)
        tw, th = text_size(draw, txt, f)
        pw = tw + 34
        draw.rounded_rectangle([cx - pw // 2, ribbon_y - 22, cx + pw // 2, ribbon_y + 22], radius=22, fill=col, outline=WHITE, width=3)
        draw.text((cx - tw // 2, ribbon_y - th // 2 - 2), txt, font=f, fill=WHITE)

    # Aşamalar arası geçiş okları ve etiketleri
    transitions = [
        (0, 1, "Kesim dosyası", False),
        (1, 2, "Paralel · Aynı dosya", True),
        (2, 3, "ROS 2 + Kesilen parça", False),
        (3, 4, "Puntalı montaj", False),
    ]
    for a_i, b_i, tlabel, is_parallel in transitions:
        mid_x = (col_xs[a_i] + card_w + col_xs[b_i]) // 2
        if is_parallel:
            # Paralel çift yön sembolü
            draw.rounded_rectangle([mid_x - 20, ribbon_y - 14, mid_x + 20, ribbon_y + 14], radius=10, fill=C_S2B, outline=WHITE, width=2)
            ptw, pth = text_size(draw, "+", F.get("black", 24))
            draw.text((mid_x - ptw // 2, ribbon_y - pth // 2 - 3), "+", font=F.get("black", 24), fill=WHITE)
        else:
            draw_arrow(draw, (mid_x - 16, ribbon_y), (mid_x + 18, ribbon_y), fill=NAVY_DARK, width=5, head_len=14, head_w=9)
        ft = F.get("bold", 15)
        tw, _ = text_size(draw, tlabel, ft)
        draw.rounded_rectangle([mid_x - tw // 2 - 10, ribbon_y - 44, mid_x + tw // 2 + 10, ribbon_y - 22], radius=8, fill=WHITE, outline=BORDER, width=1)
        draw.text((mid_x - tw // 2, ribbon_y - 42), tlabel, font=ft, fill=INK_SOFT)

    # =========================================================================
    # BAND 4: 5 KRONOLOJİK GRAFİK AŞAMA KARTI (y: 668 .. 2610)
    # =========================================================================
    cy0, cy1 = 668, 2610
    card_h = cy1 - cy0  # 1942 px

    ip1, ip2, ip3, ip4, ip5 = ips[1], ips[2], ips[3], ips[4], ips[5]

    stage_specs = [
        {
            "badge": f"İP 1  ·  AY {ip1['aylar'][0]}–{ip1['aylar'][1]}",
            "tag": "ÇG · ABK",
            "title": "Algılama, Simülasyon & Nesting",
            "sub": "Fireli levha tarama, dijital ikiz & İSG",
            "accent": C_S1,
            "img": ASSETS / "stage1_perception_nesting.jpg",
            "caption": "UR5e + RGB-D (ND/Polarize) + Kum Tabla + Dijital İkiz",
            "tasks_title": "GÖREVLER (STİCKER ALANI)",
            "tasks": [(g["numara"], short_task_text(g["numara"], g["ad"]), g["durum"]) for g in ip1["gorevler"]],
            "kpis_title": "BAŞARI ÖLÇÜTLERİ (HEDEF)",
            "kpis": [(o["numara"], *short_kpi(o["numara"], o["ad"], o["hedef"]), o["durum"]) for o in ip1["olcutler"]],
            "postit_title": "POST-İT ALANI · İP 1",
            "postit_sub": "Hücre kurulum, mAP/F1, nesting % & İSG ölçüm notları",
        },
        {
            "badge": f"İP 2 (A)  ·  AY {ip2['aylar'][0]}–{ip2['aylar'][1]}  ·  REVİZE",
            "tag": "ÇG · TÖ · ABK",
            "title": "Kalem / Marker ile Doğrulama",
            "sub": "Robotla kesim yok: algoritma & metrik kanıtı",
            "accent": C_S2A,
            "img": ASSETS / "stage2a_marker_validation.jpg",
            "caption": "UR5e Kalem/Marker Uç + Projeksiyon + Admitans",
            "tasks_title": "ROBOT DOĞRULAMA GÖREVLERİ",
            "tasks": [(g["numara"], short_task_text(g["numara"], g["ad"]), g["durum"]) for g in ip2["gorevler"]],
            "kpis_title": "DOĞRULAMA METRİKLERİ (HEDEF)",
            "kpis": [(o["numara"], *short_kpi(o["numara"], o["ad"], o["hedef"]), o["durum"]) for o in ip2["olcutler"]],
            "postit_title": "POST-İT ALANI · İP 2A (ROBOT)",
            "postit_sub": "Kalem çizim RMSE, overshoot, temas kuvveti (N) notları",
        },
        {
            "badge": "İP 2 (B)  ·  AY 3–12  ·  ÖN BAŞVURU 1–3",
            "tag": "xTool + UR5e",
            "title": "xTool MetalFab & Parça Transferi",
            "sub": "Gerçek CNC kesim, API kamera & parça toplama",
            "accent": C_S2B,
            "img": ASSETS / "stage2b_xtool_transfer.jpg",
            "caption": "xTool MetalFab CNC + Dahili API/Kamera + UR5e Toplama",
            "tasks_title": "xTOOL & TRANSFER ADIMLARI",
            "tasks": [
                (x["numara"], short_task_text(x["numara"], x["ad"]), x["durum"])
                for x in (ip2.get("xtool_entegrasyon") or [])
            ],
            "kpis_title": "ENTEGRASYON HEDEFLERİ",
            "kpis": [
                ("M1", "xTool nesting & sac kesim kalitesi", "Parametre seti", "olculmedi"),
                ("M2", "Makine API / dahili eyleyici kamera", "Erişim / Kontrol", "olculmedi"),
                ("M3", "Kapak açıkken UR5e parça toplama", "Otonom alma", "olculmedi"),
                ("M4", "Kaynak alanına güvenli teslimat", "İP 3'e besleme", "olculmedi"),
            ],
            "postit_title": "POST-İT ALANI · xTOOL & API",
            "postit_sub": "Kesim ayarları, API/eyleyici bulguları & tutucu notları",
        },
        {
            "badge": f"İP 3  ·  AY {ip3['aylar'][0]}–{ip3['aylar'][1]}",
            "tag": "ÇG · ET · TÖ · ABK",
            "title": "Parça Lokalizasyonu & Punta",
            "sub": "Çoklu-görüş CAD kayıt, dikiş & sözsüz jest",
            "accent": C_S3,
            "img": ASSETS / "stage3_localization_tacking.jpg",
            "caption": "Çoklu-Görüş RGB-D + CAD Kayıt + Punta + El Jesti",
            "tasks_title": "GÖREVLER (STİCKER ALANI)",
            "tasks": [(g["numara"], short_task_text(g["numara"], g["ad"]), g["durum"]) for g in ip3["gorevler"]],
            "kpis_title": "BAŞARI ÖLÇÜTLERİ (HEDEF)",
            "kpis": [(o["numara"], *short_kpi(o["numara"], o["ad"], o["hedef"]), o["durum"]) for o in ip3["olcutler"]],
            "postit_title": "POST-İT ALANI · İP 3",
            "postit_sub": "Metal parça ICP fitness/RMSE, punta & jest test notları",
        },
        {
            "badge": f"İP 4  ·  AY {ip4['aylar'][0]}–{ip4['aylar'][1]}",
            "tag": "ET · TÖ · ABK",
            "title": "İşbirlikçi Kaynak (pHRI)",
            "sub": "Kademeli kaynak, admitans & tel kurtarma",
            "accent": C_S4,
            "img": ASSETS / "stage4_collaborative_welding.jpg",
            "caption": "Kontakt Lazer Torç + Kablo Askısı + Operatör İşbirliği",
            "tasks_title": "GÖREVLER (KADEMELİ GEÇİŞ)",
            "tasks": [(g["numara"], short_task_text(g["numara"], g["ad"]), g["durum"]) for g in ip4["gorevler"]],
            "kpis_title": "BAŞARI ÖLÇÜTLERİ (HEDEF)",
            "kpis": [(o["numara"], *short_kpi(o["numara"], o["ad"], o["hedef"]), o["durum"]) for o in ip4["olcutler"]],
            "postit_title": "POST-İT ALANI · İP 4",
            "postit_sub": "Açısal bozulma (°), tel kurtarma & pHRI deney notları",
        },
    ]

    for idx, st in enumerate(stage_specs):
        x0 = col_xs[idx]
        x1 = x0 + card_w
        acc = st["accent"]
        acc_light = lighten(acc, 0.91)
        acc_border = lighten(acc, 0.55)

        # Kart gölgesi + gövdesi
        draw.rounded_rectangle([x0 + 5, cy0 + 6, x1 + 5, cy1 + 6], radius=22, fill=(224, 230, 239))
        draw.rounded_rectangle([x0, cy0, x1, cy1], radius=22, fill=WHITE, outline=acc_border, width=3)

        # 1) Kart Üst Başlığı (h = 132)
        hdr_h = 132
        draw.rounded_rectangle([x0, cy0, x1, cy0 + hdr_h], radius=22, fill=acc)
        draw.rectangle([x0, cy0 + hdr_h - 22, x1, cy0 + hdr_h], fill=acc)

        # Üst rozet + ekip etiketi
        draw_pill(draw, x0 + 20, cy0 + 16, st["badge"], bg=WHITE, fg=acc, font=F.get("black", 18), pad_x=13, pad_y=4)
        tw_tag, _ = text_size(draw, st["tag"], F.get("bold", 17))
        draw.text((x1 - 94 - tw_tag, cy0 + 21), st["tag"], font=F.get("bold", 17), fill=lighten(acc, 0.78))

        # Başlık & alt başlık
        draw.text((x0 + 20, cy0 + 54), st["title"], font=F.get("black", 31), fill=WHITE)
        draw.text((x0 + 20, cy0 + 95), st["sub"], font=F.get("medium", 20), fill=lighten(acc, 0.82))

        # Sağ üst büyük İP ONAY sticker hedefi
        draw.ellipse([x1 - 80, cy0 + 22, x1 - 18, cy0 + 84], fill=WHITE, outline=lighten(acc, 0.75), width=3)
        draw_sticker_target(draw, x1 - 49, cy0 + 53, 27, acc, clean=True, label="ONAY")

        # 2) İzometrik İllüstrasyon Bölgesi (y: cy0+132 .. cy0+774, h=642)
        img_y0 = cy0 + hdr_h
        img_y1 = img_y0 + 642
        draw.rectangle([x0 + 3, img_y0, x1 - 3, img_y1], fill=WHITE)
        paste_illustration(img, st["img"], (x0 + 16, img_y0 + 4, x1 - 16, img_y1 - 38), pad=4)

        # İllüstrasyon alt şerit etiketi
        draw.rectangle([x0 + 3, img_y1 - 36, x1 - 3, img_y1], fill=acc_light)
        draw.line([(x0 + 3, img_y1 - 36), (x1 - 3, img_y1 - 36)], fill=lighten(acc, 0.72), width=2)
        draw.line([(x0 + 3, img_y1), (x1 - 3, img_y1)], fill=lighten(acc, 0.72), width=2)
        cw_cap, _ = text_size(draw, st["caption"], F.get("bold", 18))
        draw.text((x0 + (card_w - cw_cap) // 2, img_y1 - 30), st["caption"], font=F.get("bold", 18), fill=acc)

        # 3) GÖREVLER Bölümü (y: img_y1 .. img_y1+530)
        t_y0 = img_y1 + 12
        draw.text((x0 + 22, t_y0), st["tasks_title"], font=F.get("black", 18), fill=acc)
        draw.line([(x0 + 22, t_y0 + 26), (x1 - 22, t_y0 + 26)], fill=lighten(acc, 0.70), width=2)

        tasks = st["tasks"]
        t_area_y = t_y0 + 34
        t_area_h = 492
        n_t = len(tasks)
        slot_h = t_area_h // max(n_t, 4)

        for ti, (num, title_txt, durum) in enumerate(tasks):
            ry = t_area_y + ti * slot_h
            cy_row = ry + slot_h // 2
            if ti > 0:
                draw.line([(x0 + 22, ry), (x1 - 22, ry)], fill=(238, 242, 247), width=1)
            # Sticker hedef çemberi
            draw_sticker_target(draw, x0 + 48, cy_row, 21, acc, status=durum, clean=clean)
            # Görev numara rozeti (satır merkezine hizalı)
            f_num = F.get("black", 19)
            _, nh = text_size(draw, num, f_num)
            nw = draw_pill(draw, x0 + 80, cy_row - (nh + 8) // 2, num, bg=acc_light, fg=acc, font=f_num, pad_x=10, pad_y=3, radius=8)
            # Opsiyonel hafif başlangıç durumu etiketi (satır merkezine hizalı)
            right_reserve = 22
            if not clean and durum in ("suruyor", "altyapi", "tamam"):
                st_lbl, st_col = STATUS_META[durum]
                f_st = F.get("bold", 15)
                stw, sth = text_size(draw, st_lbl, f_st)
                draw_pill(
                    draw, x1 - 22 - (stw + 18), cy_row - (sth + 8) // 2,
                    st_lbl, bg=lighten(st_col, 0.87), fg=st_col, font=f_st, pad_x=9, pad_y=3, outline=lighten(st_col, 0.55),
                )
                right_reserve = stw + 48
            # Görev metni (2-3 satır, satır merkezine hizalı)
            text_x = x0 + 80 + nw + 14
            avail_w = (x1 - right_reserve) - text_x
            f_t = F.get("semibold", 21 if n_t <= 4 else 20)
            lines = wrap_text(draw, title_txt, f_t, avail_w, max_lines=3)
            line_h = 26 if n_t <= 4 else 24
            total_th = len(lines) * line_h
            ty_start = cy_row - total_th // 2 - 2
            for li, ln in enumerate(lines):
                draw.text((text_x, ty_start + li * line_h), ln, font=f_t, fill=INK)

        # 4) BAŞARI ÖLÇÜTLERİ Bölümü (y: cy1-640 .. cy1-280, h=360)
        k_y0 = cy1 - 636
        k_y1 = cy1 - 278
        draw.rectangle([x0 + 3, k_y0, x1 - 3, k_y1], fill=CARD_TINT)
        draw.line([(x0 + 3, k_y0), (x1 - 3, k_y0)], fill=BORDER, width=2)
        draw.text((x0 + 22, k_y0 + 10), st["kpis_title"], font=F.get("black", 18), fill=NAVY_DARK)

        kpis = st["kpis"]
        k_area_y = k_y0 + 40
        k_area_h = (k_y1 - k_area_y) - 8
        k_slot = k_area_h // max(len(kpis), 3)

        for ki, (knum, kname, khedef, kdurum) in enumerate(kpis):
            ky = k_area_y + ki * k_slot
            kcy = ky + k_slot // 2
            if ki > 0:
                draw.line([(x0 + 22, ky), (x1 - 22, ky)], fill=(228, 234, 242), width=1)
            draw_sticker_target(draw, x0 + 46, kcy, 18, acc, status=kdurum, clean=clean)
            # Sağda hedef metrik rozeti
            f_h = F.get("black", 17)
            hw, hh = text_size(draw, khedef, f_h)
            pill_w = hw + 22
            px = x1 - 20 - pill_w
            draw_pill(draw, px, kcy - (hh + 10) // 2, khedef, bg=acc_light, fg=acc, font=f_h, pad_x=11, pad_y=4, outline=lighten(acc, 0.55), radius=10)
            # Sol/orta ölçüt metni
            k_txt_x = x0 + 76
            k_avail = (px - 12) - k_txt_x
            f_k = F.get("medium", 19)
            klines = wrap_text(draw, f"{knum}  {kname}", f_k, k_avail, max_lines=2)
            kh_tot = len(klines) * 23
            for li, ln in enumerate(klines):
                draw.text((k_txt_x, kcy - kh_tot // 2 - 2 + li * 23), ln, font=f_k, fill=INK)

        # 5) POST-İT ALANI (kart altı, y: cy1-266 .. cy1-16, h=250)
        draw_postit_zone(
            draw,
            (x0 + 18, cy1 - 266, x1 - 18, cy1 - 16),
            st["postit_title"],
            st["postit_sub"],
            acc,
        )

    # Kartlar arası büyük grafik akış okları (illüstrasyon hizasında)
    arrow_y = cy0 + 440
    for i in range(4):
        ax0 = col_xs[i] + card_w + 4
        ax1 = col_xs[i + 1] - 4
        mx = (ax0 + ax1) // 2
        ac = C_S2B if i == 1 else NAVY_DARK
        draw.ellipse([ax0 - 8, arrow_y - 24, ax1 + 8, arrow_y + 24], fill=WHITE, outline=ac, width=3)
        if i == 1:
            # 2A <-> 2B paralel bağlantısı ('+' simgesi)
            draw.line([(mx - 10, arrow_y), (mx + 10, arrow_y)], fill=ac, width=5)
            draw.line([(mx, arrow_y - 10), (mx, arrow_y + 10)], fill=ac, width=5)
        else:
            draw_arrow(draw, (ax0 - 1, arrow_y), (ax1 + 2, arrow_y), fill=ac, width=6, head_len=14, head_w=10)

    # =========================================================================
    # BAND 5: İP 5 SÜREKLİ ENTEGRASYON, DOĞRULAMA & ÇIKTILAR (y: 2656 .. 3418)
    # =========================================================================
    # Yukarı geri besleme okları (İP 5 -> İP 1–4)
    for idx in range(5):
        cx = col_cxs[idx]
        draw_arrow(draw, (cx, 2656), (cx, 2614), fill=C_S5, width=4, head_len=13, head_w=8, dashed=True)
    fb_lbl = "İP 5 ÖLÇÜM-GÜDÜMLÜ KAPALI DÖNGÜ İYİLEŞTİRME & SİSTEM ENTEGRASYON GERİ BESLEMESİ"
    fb_w, _ = text_size(draw, fb_lbl, F.get("black", 18))
    pill_x0 = W // 2 - fb_w // 2 - 42
    pill_x1 = W // 2 + fb_w // 2 + 42
    draw.rounded_rectangle([pill_x0, 2620, pill_x1, 2650], radius=12, fill=WHITE, outline=C_S5, width=2)
    # Sol ve sağ küçük yukarı ok üçgenleri (font bağımsız vektör)
    draw.polygon([(pill_x0 + 20, 2627), (pill_x0 + 13, 2641), (pill_x0 + 27, 2641)], fill=C_S5)
    draw.polygon([(pill_x1 - 20, 2627), (pill_x1 - 27, 2641), (pill_x1 - 13, 2641)], fill=C_S5)
    draw.text((W // 2 - fb_w // 2, 2624), fb_lbl, font=F.get("black", 18), fill=C_S5)

    b5_x0, b5_y0, b5_x1, b5_y1 = 60, 2656, W - 60, 3418
    draw.rounded_rectangle([b5_x0 + 5, b5_y0 + 6, b5_x1 + 5, b5_y1 + 6], radius=22, fill=(224, 230, 239))
    draw.rounded_rectangle([b5_x0, b5_y0, b5_x1, b5_y1], radius=22, fill=WHITE, outline=lighten(C_S5, 0.45), width=3)

    # İP 5 Üst Başlık Bandı (h = 74)
    draw.rounded_rectangle([b5_x0, b5_y0, b5_x1, b5_y0 + 74], radius=22, fill=C_S5)
    draw.rectangle([b5_x0, b5_y0 + 52, b5_x1, b5_y0 + 74], fill=C_S5)
    draw_pill(draw, b5_x0 + 22, b5_y0 + 18, "İP 5  ·  AY 1–24 (SÜREKLİ OMURGA)", bg=WHITE, fg=C_S5, font=F.get("black", 20), pad_x=16, pad_y=5)
    draw.text((b5_x0 + 445, b5_y0 + 18), "PROJE YÖNETİMİ, SİSTEM-SEVİYESİNDE ENTEGRASYON, DOĞRULAMA & İYİLEŞTİRME", font=F.get("black", 30), fill=WHITE)
    draw.text((b5_x1 - 470, b5_y0 + 24), "Ekip: ÇG · ET · TÖ · ABK", font=F.get("bold", 21), fill=(203, 213, 225))
    draw.ellipse([b5_x1 - 78, b5_y0 + 8, b5_x1 - 20, b5_y0 + 66], fill=WHITE, outline=lighten(C_S5, 0.7), width=2)
    draw_sticker_target(draw, b5_x1 - 49, b5_y0 + 37, 25, C_S5, clean=True, label="ONAY")

    body_y0 = b5_y0 + 88
    body_y1 = b5_y1 - 18

    # 3 Sütun: Sol (İP 5 Görevleri + Riskler), Orta (İP 5 Sistem Ölçütleri), Sağ (Akademik Çıktılar + Büyük Post-it)
    c1_x0, c1_x1 = b5_x0 + 24, b5_x0 + 1740
    c2_x0, c2_x1 = c1_x1 + 36, c1_x1 + 36 + 1570
    c3_x0, c3_x1 = c2_x1 + 36, b5_x1 - 24

    # Dikey ayırıcılar
    draw.line([(c1_x1 + 18, body_y0), (c1_x1 + 18, body_y1)], fill=BORDER, width=2)
    draw.line([(c2_x1 + 18, body_y0), (c2_x1 + 18, body_y1)], fill=BORDER, width=2)

    # --- Sütun 1: İP 5 Görevleri (2 sütunlu ızgara) + Risk/B Planı şeridi
    draw.text((c1_x0, body_y0), "İP 5 GÖREVLERİ (5.1 – 5.7)  ·  STİCKER ALANI", font=F.get("black", 20), fill=C_S5)
    draw.line([(c1_x0, body_y0 + 28), (c1_x1, body_y0 + 28)], fill=lighten(C_S5, 0.65), width=2)

    ip5_tasks = [(g["numara"], short_task_text(g["numara"], g["ad"]), g["durum"]) for g in ip5["gorevler"]]
    sub_w = (c1_x1 - c1_x0 - 24) // 2
    t5_y0 = body_y0 + 38
    t5_row_h = 112
    for ti, (num, txt, durum) in enumerate(ip5_tasks):
        sc = ti % 2
        sr = ti // 2
        rx = c1_x0 + sc * (sub_w + 24)
        ry = t5_y0 + sr * t5_row_h
        rcy = ry + t5_row_h // 2 - 4
        draw.rounded_rectangle([rx, ry + 4, rx + sub_w, ry + t5_row_h - 6], radius=12, fill=CARD_TINT, outline=(226, 232, 240), width=1)
        draw_sticker_target(draw, rx + 32, rcy, 20, C_S5, status=durum, clean=clean)
        _, n5h = text_size(draw, num, F.get("black", 18))
        nw = draw_pill(draw, rx + 62, rcy - (n5h + 8) // 2, num, bg=lighten(C_S5, 0.86), fg=C_S5, font=F.get("black", 18), pad_x=10, pad_y=3, radius=8)
        right_res = 14
        if not clean and durum in ("suruyor", "altyapi", "tamam"):
            sl, sc_col = STATUS_META[durum]
            stw, sth = text_size(draw, sl, F.get("bold", 15))
            draw_pill(draw, rx + sub_w - 12 - (stw + 16), rcy - (sth + 8) // 2, sl, bg=lighten(sc_col, 0.87), fg=sc_col, font=F.get("bold", 15), pad_x=8, pad_y=3, outline=lighten(sc_col, 0.55))
            right_res = stw + 38
        tx = rx + 62 + nw + 12
        f5 = F.get("semibold", 20)
        lines = wrap_text(draw, txt, f5, (rx + sub_w - right_res) - tx, max_lines=3)
        lh = 25
        y_st = rcy - (len(lines) * lh) // 2 - 2
        for li, ln in enumerate(lines):
            draw.text((tx, y_st + li * lh), ln, font=f5, fill=INK)

    # Risk & B Planı Özet Kutusu (Sütun 1 alt kısım — 8. hücre boşluğu + alt şerit)
    r_y0 = t5_y0 + 4 * t5_row_h + 10
    draw.rounded_rectangle([c1_x0, r_y0, c1_x1, body_y1], radius=14, fill=(254, 247, 247), outline=(245, 198, 198), width=2)
    draw.text((c1_x0 + 18, r_y0 + 12), "RİSK & B PLANI TETİKLERİ (BÖLÜM 6.3)", font=F.get("black", 18), fill=(185, 28, 28))
    risks = [
        ("Parlama/Yansıma →", "Stop-and-Scan veya mekanik diyafram"),
        ("Nesting Sıkışma →", "Sparrow (CDE) trigonometrik ceza"),
        ("Eklem Sürtünmesi →", "Seri Admitans-Empedans kontrolü"),
        ("Simülasyon/GPU →", "Isaac Sim yerine Gazebo / MuJoCo"),
    ]
    rw_half = (c1_x1 - c1_x0 - 40) // 2
    for ri, (rk, rv) in enumerate(risks):
        rx = c1_x0 + 18 + (ri % 2) * (rw_half + 12)
        ry = r_y0 + 42 + (ri // 2) * 34
        draw.text((rx, ry), rk, font=F.get("black", 18), fill=(153, 27, 27))
        rkw, _ = text_size(draw, rk, F.get("black", 18))
        draw.text((rx + rkw + 8, ry), rv, font=F.get("medium", 18), fill=INK)

    # --- Sütun 2: Sistem-Seviyesi Başarı Ölçütleri (Ö5.1 – Ö5.7)
    draw.text((c2_x0, body_y0), "SİSTEM-SEVİYESİ BAŞARI ÖLÇÜTLERİ (Ö5.1 – Ö5.7)", font=F.get("black", 20), fill=C_S5)
    draw.line([(c2_x0, body_y0 + 28), (c2_x1, body_y0 + 28)], fill=lighten(C_S5, 0.65), width=2)

    o5_list = [(o["numara"], *short_kpi(o["numara"], o["ad"], o["hedef"]), o["durum"]) for o in ip5["olcutler"]]
    o5_y0 = body_y0 + 38
    o5_h = (body_y1 - o5_y0) // len(o5_list)
    for oi, (onum, oname, ohedef, odurum) in enumerate(o5_list):
        oy = o5_y0 + oi * o5_h
        ocy = oy + o5_h // 2
        if oi > 0:
            draw.line([(c2_x0, oy), (c2_x1, oy)], fill=(232, 237, 244), width=1)
        draw_sticker_target(draw, c2_x0 + 28, ocy, 20, C_S5, status=odurum, clean=clean)
        f_h = F.get("black", 19)
        hw, hh = text_size(draw, ohedef, f_h)
        pw = hw + 26
        px = c2_x1 - pw
        draw_pill(draw, px, ocy - (hh + 12) // 2, ohedef, bg=lighten(C_S5, 0.89), fg=C_S5, font=f_h, pad_x=13, pad_y=5, outline=lighten(C_S5, 0.55), radius=10)
        nw = draw_pill(draw, c2_x0 + 60, ocy - 16, f"Ö{onum}", bg=CARD_TINT, fg=INK_SOFT, font=F.get("bold", 17), pad_x=9, pad_y=3, outline=BORDER, radius=8)
        draw.text((c2_x0 + 60 + nw + 12, ocy - 14), oname, font=F.get("semibold", 21), fill=INK)

    # --- Sütun 3: Akademik Çıktılar + Büyük Genel Post-it Panosu
    draw.text((c3_x0, body_y0), "AKADEMİK ÇIKTILAR & PROJE HEDEFLERİ", font=F.get("black", 20), fill=NAVY_DARK)
    draw.line([(c3_x0, body_y0 + 28), (c3_x1, body_y0 + 28)], fill=lighten(NAVY_DARK, 0.70), width=2)

    outputs = [
        ("Açık Erişim Makale", "≥ 2 Q1 veya 3 Q1/Q2 (IEEE / Elsevier)"),
        ("Uluslararası Bildiri", "ICRA / IROS vb. (≥ 1 bildiri)"),
        ("Lisansüstü İnsan Kaynağı", "≥ 2 Yüksek Lisans Tezi (ODTÜ & AYBÜ)"),
        ("Fikri Mülkiyet / Patent", "Tabla, Kablaj, Punta, Tel Kurtarma (TTO)"),
        ("Yeni Büyük Fon Başvurusu", "Ufuk Avrupa (Horizon) / TÜBİTAK 1004"),
    ]
    out_y0 = body_y0 + 38
    out_rh = 56
    for idx_o, (ot, od) in enumerate(outputs):
        oy = out_y0 + idx_o * out_rh
        ocy = oy + out_rh // 2
        if idx_o > 0:
            draw.line([(c3_x0, oy), (c3_x1, oy)], fill=(234, 239, 245), width=1)
        draw_sticker_target(draw, c3_x0 + 24, ocy, 18, NAVY_DARK, clean=True)
        draw.text((c3_x0 + 54, ocy - 13), ot, font=F.get("black", 20), fill=NAVY_DARK)
        tw_ot, _ = text_size(draw, ot, F.get("black", 20))
        draw.text((c3_x0 + 54 + tw_ot + 14, ocy - 12), f"·  {od}", font=F.get("medium", 19), fill=INK_SOFT)

    # Büyük Genel Post-it Panosu
    gp_y0 = out_y0 + len(outputs) * out_rh + 18
    draw_postit_zone(
        draw,
        (c3_x0, gp_y0, c3_x1, body_y1),
        "GENEL PROJE POST-İT PANOSU  (TOPLANTI · SPRİNT · BLOKER · KARARLAR)",
        "Haftalık toplantı aksiyonları, xTool API deneme sonuçları, satın alma & deney takvimi notları",
        NAVY_DARK,
    )

    # =========================================================================
    # BAND 6: ALT BİLGİ ŞERİDİ (y: 3432 .. 3500)
    # =========================================================================
    draw.text(
        (64, 3446),
        f"Kaynak: ADEP 2026 Kabul Edilen 2. Aşama Başvuru Formu (Bölüm 5–6) + İP 2 Uygulama Revizyonu (xTool MetalFab CNC & Ön Başvuru Aşama 1–3)  ·  Güncelleme: {p.get('guncelleme', '')}",
        font=F.get("medium", 20), fill=INK_MUTED,
    )
    r_foot = "Baskı Ölçeği: ISO A1 (841×594 mm) / A2 (594×420 mm) / A3 Yatay  ·  Üretim: adep_ilerleme.yaml → build_wall_poster.py"
    rf_w, _ = text_size(draw, r_foot, F.get("semibold", 20))
    draw.text((W - 64 - rf_w, 3446), r_foot, font=F.get("semibold", 20), fill=INK_SOFT)

    return img


def render_html_wrapper(png_path: Path, doc: dict) -> str:
    """Tarayıcıdan doğrudan A1/A2/A3 yatay yazdırılabilen tek-dosya HTML sarmalayıcı."""
    b64 = base64.b64encode(png_path.read_bytes()).decode("ascii")
    title = html.escape(doc["proje"]["baslik"] + " — Duvar Panosu (ADEP 2026)")
    return f"""<!DOCTYPE html>
<html lang="tr">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title}</title>
<style>
  @page {{ size: A1 landscape; margin: 0; }}
  * {{ box-sizing: border-box; }}
  html, body {{
    margin: 0; padding: 0; background: #1e293b;
    font-family: -apple-system, "Segoe UI", Roboto, Arial, sans-serif;
  }}
  .toolbar {{
    position: sticky; top: 0; z-index: 10;
    display: flex; align-items: center; justify-content: space-between;
    padding: 10px 20px; background: #0f172a; color: #e2e8f0; font-size: 14px;
    border-bottom: 1px solid #334155;
  }}
  .toolbar button {{
    background: #2563eb; color: #fff; border: none; border-radius: 6px;
    padding: 7px 14px; font-weight: 600; cursor: pointer;
  }}
  .toolbar button:hover {{ background: #1d4ed8; }}
  .sheet {{
    padding: 18px; display: flex; justify-content: center;
  }}
  .sheet img {{
    width: 100%; max-width: 1920px; height: auto; display: block;
    box-shadow: 0 20px 60px rgba(0,0,0,.45); border-radius: 6px; background: #fff;
  }}
  @media print {{
    .toolbar {{ display: none; }}
    html, body {{ background: #fff; }}
    .sheet {{ padding: 0; }}
    .sheet img {{ width: 100vw; max-width: none; height: auto; box-shadow: none; border-radius: 0; }}
  }}
</style>
</head>
<body>
  <div class="toolbar">
    <div><strong>ADEP 2026 Duvar Panosu</strong> · ISO A1/A2/A3 Yatay (4960×3508 px) · Sticker &amp; Post-it Uyumlu</div>
    <button onclick="window.print()">Yazdır / PDF Kaydet (A1/A2/A3 Yatay)</button>
  </div>
  <div class="sheet">
    <img src="data:image/png;base64,{b64}" alt="{title}">
  </div>
</body>
</html>
"""


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", default=str(HERE / "adep_ilerleme.yaml"))
    ap.add_argument("--out-prefix", default=str(HERE / "adep_duvar_panosu"))
    ap.add_argument("--clean", action="store_true", help="Mevcut durum etiketleri olmadan tamamen boş sticker panosu üret")
    args = ap.parse_args()

    doc = yaml.safe_load(Path(args.data).read_text(encoding="utf-8"))
    poster = render_poster(doc, clean=args.clean)

    prefix = Path(args.out_prefix)
    png_out = prefix.with_suffix(".png")
    pdf_out = prefix.with_suffix(".pdf")
    html_out = prefix.with_suffix(".html")

    # 150 DPI -> 4960 / 150 = 33.067 in = 839.9 mm, 3508 / 150 = 23.387 in = 594.0 mm (tam A1 yatay!)
    poster.save(png_out, format="PNG", dpi=(150, 150), optimize=True)
    poster.save(pdf_out, format="PDF", resolution=150.0)
    html_out.write_text(render_html_wrapper(png_out, doc), encoding="utf-8")

    print(f"PNG yazıldı : {png_out} ({poster.size[0]}x{poster.size[1]} px, A1 @ 150 DPI)")
    print(f"PDF yazıldı : {pdf_out} (840x594 mm A1 Yatay)")
    print(f"HTML yazıldı: {html_out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
