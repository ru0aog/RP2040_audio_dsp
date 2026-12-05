#!/usr/bin/env python3  
# tools/font16x24_gen.py — генератор FONT16x24 для af_oled.cpp  
# Зависимость: pip install pillow  
#  
# Рендерит CHARS шрифтом TTF в битмап 16x24 и пишет таблицу в font.txt  
# в формате [колонка][страница] (page = 8 px, бит0 = верхний пиксель),  
# как в SSD1306 GDDRAM — вставляется в af_oled.cpp как есть.  
#  
# TTF-файл кладётся рядом со скриптом (tools/). font.txt и  
# font_preview.png пишутся рядом со скриптом, независимо от того,  
# откуда запущен.  
#  
# Запуск:  python tools/font16x24_gen.py
# Превью:  SAVE_PREVIEW = True -> font_preview.png (все глифы в ряд, x8).  
  
import os  
import sys  
from PIL import Image, ImageDraw, ImageFont  
  
HERE         = os.path.dirname(os.path.abspath(__file__))  
FONT_PATH    = os.path.join(HERE, "courbd.ttf")  # Courier New Bold;  
                                                 # "consolab.ttf" — Consolas Bold  
FONT_SIZE    = 22        # ~H-2; если глифы упираются в края — уменьшите до 20  
CHARS        = "0123456789-ЗАПИСЬ"   # 11..16 — буквы для надписи ЗАПИСЬ  
W, H         = 16, 24    # ширина глифа, высота (3 страницы по 8 px)  
THRESH       = 128       # порог бинаризации: 96 — жирнее, 160 — тоньше  
SAVE_PREVIEW = True      # сохранять font_preview.png для проверки глазами  
SCALE        = 8         # масштаб превью: глиф 16x24 -> 128x192  
FILL_HEIGHT  = True      # растягивать глиф на всю высоту H (для низких шрифтов)  
  
PREVIEWS = []            # (ch, Image) для общего листа превью  
  
def render(ch, font):  
    # Рендерим в большом поле с антиалиасингом (режим "L"),  
    # потом центрируем и порогуем — края гладкие, толщина управляется THRESH.  
    img = Image.new("L", (64, 64), 0)  
    d   = ImageDraw.Draw(img)  
    d.text((8, 8), ch, font=font, fill=255)  
    bbox = img.getbbox()  
    if not bbox:  
        return [[0, 0, 0]] * W  
    g = img.crop(bbox)  
    # Растягиваем на всю высоту H с сохранением пропорций;  
    # если ширина вылезла за W — сжимаем по ширине.  
    if FILL_HEIGHT:  
        nw = max(1, g.width * H // g.height)  
        g  = g.resize((nw, H), Image.LANCZOS)  
        if g.width > W:  
            nh = max(1, g.height * W // g.width)  
            g  = g.resize((W, nh), Image.LANCZOS)  
    elif g.height > H:  
        nw = max(1, g.width * H // g.height)  
        g  = g.resize((nw, H), Image.LANCZOS)  
    out = Image.new("L", (W, H), 0)  
    out.paste(g, ((W - g.width) // 2, (H - g.height) // 2))  # по центру  
    if SAVE_PREVIEW:  
        PREVIEWS.append((ch, out))  
    px = out.load()  
    cols = []  
    for x in range(W):  
        col = []  
        for page in range(3):  
            b = 0  
            for bit in range(8):  
                if px[x, page * 8 + bit] > THRESH:  
                    b |= 1 << bit  
            col.append(b)  
        cols.append(col)  
    return cols  
  
def save_preview():  
    # Общий лист: все глифы в ряд, увеличены в SCALE раз, с подписями.  
    cw    = W * SCALE + 8                       # ширина ячейки с отступом  
    sheet = Image.new("L", (cw * len(PREVIEWS), H * SCALE + 16), 0)  
    d     = ImageDraw.Draw(sheet)  
    for i, (ch, g) in enumerate(PREVIEWS):  
        big = g.resize((W * SCALE, H * SCALE), Image.NEAREST)  
        sheet.paste(big, (i * cw + 4, 0))  
        d.text((i * cw + 4, H * SCALE + 2), ch, fill=255)  
    pv = os.path.join(HERE, "font_preview.png")  
    sheet.save(pv)  
    print(f"OK: {pv}")  
  
def main():  
    if not os.path.isfile(FONT_PATH):  
        sys.exit(f"ERR: шрифт не найден: {FONT_PATH}\n"  
                 f"Положите TTF рядом со скриптом или поправьте FONT_PATH.")  
    font = ImageFont.truetype(FONT_PATH, FONT_SIZE)  
  
    lines = ["static const uint8_t FONT16x24[][16][3] = {"]  
    for ch in CHARS:  
        cols = render(ch, font)  
        lines.append(f"    {{ // '{ch}'")  
        for x in range(0, W, 4):  
            trip = ", ".join(  
                "{{0x{:02X},0x{:02X},0x{:02X}}}".format(*cols[x + i])  
                for i in range(min(4, W - x)))  
            lines.append(f"        {trip},")  
        lines.append("    },")  
    lines.append("};")  
  
    out_path = os.path.join(HERE, "font.txt")  
    with open(out_path, "w", encoding="utf-8") as f:  
        f.write("\n".join(lines) + "\n")  
    print(f"OK: {out_path} ({len(CHARS)} glyphs)")  
  
    if SAVE_PREVIEW:  
        save_preview()  
  
if __name__ == "__main__":  
    main()
