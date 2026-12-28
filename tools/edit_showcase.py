#!/usr/bin/env python3
"""Собирает ролик и GIF из записи Gazebo и телеметрии ROS."""

import argparse
from bisect import bisect_right
from functools import lru_cache
import json
from pathlib import Path
import subprocess

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont


WIDTH, HEIGHT, FPS = 1280, 720, 24
MINT = '#78ecde'
WHITE = '#eef5fa'
PALE = '#b7c8d4'
ORANGE = '#ffae64'
INK = '#0b1621'
SECTIONS = (
    'Задание', 'Поиск', 'Подъём', 'Маршрут', 'Разгрузка', 'Зарядка',
)
PHASES = {
    'TO_PICKUP': (0, 'Робот едет за грузом', 'Коробка № 3 → зона B'),
    'IDENTIFYING': (1, 'Камера считывает метку', 'Тележка № 03'),
    'ALIGNING': (1, 'Робот заезжает под тележку', 'Камера и колёсная одометрия'),
    'LIFTING': (2, 'Робот поднимает тележку', 'Фиксатор закрыт, подъёмник идёт вверх'),
    'CARGO_SECURED': (2, 'Груз поднят', 'Nav2 учитывает габариты тележки'),
    'AISLE_OBSTACLE': (3, 'В проходе препятствие', 'Лидар видит тележку поперёк маршрута'),
    'IN_TRANSIT': (3, 'Объезд препятствия', 'План Nav2 и фактический путь'),
    'POSITIONING': (4, 'Робот выравнивает груз в зоне B', 'Точный подъезд с поднятой тележкой'),
    'UNLOADING': (4, 'Робот опускает груз', 'Фиксатор откроется после опускания'),
    'DELIVERED': (4, 'Груз в зоне B', 'Тележка стоит на полу'),
    'RETURNING': (5, 'Робот возвращается на базу', 'Nav2 учитывает габариты пустого робота'),
    'DOCKING': (5, 'Робот стыкуется с зарядкой', 'Станция 01'),
    'DOCKED': (5, 'Робот на зарядке', 'Коробка № 3 доставлена в зону B'),
}
COMMAND = "ros2 run warehouse_amr deliver 'Забери третью коробку и оставь её в зоне B'"
TERMINAL_SECONDS = 4.0


@lru_cache(maxsize=None)
def font(size, style='regular'):
    choices = {'regular': 'DejaVuSans', 'bold': 'DejaVuSans-Bold', 'mono': 'DejaVuSansMono-Bold'}
    return ImageFont.truetype(f'/usr/share/fonts/truetype/dejavu/{choices[style]}.ttf', size)


def clips(phases, directory):
    observed = [i for i, phase in enumerate(phases) if phase.get('file')]
    for index in observed:
        phase = phases[index]
        filename = directory / phase['file']
        capture = cv2.VideoCapture(str(filename))
        end = int(capture.get(cv2.CAP_PROP_FRAME_COUNT))
        begin = 0
        following = next((i for i in observed if i > index), len(phases))
        for i in range(index, following):
            step = phases[i]
            finish = end if i + 1 == following else round(phases[i + 1]['sim_time'] * FPS) - phase['first_frame']
            finish = min(end, max(begin, finish))
            if finish > begin and step['phase'] in PHASES:
                # Keep the lift and release at simulated speed. Compress longer drives.
                speed = {'TO_PICKUP': 2, 'ALIGNING': 2, 'CARGO_SECURED': 2, 'POSITIONING': 2,
                         'IN_TRANSIT': 2, 'RETURNING': 3}.get(step['phase'], 1)
                if step['phase'] == 'DOCKED':
                    if not step['cargo']:
                        begin = max(begin, finish - FPS * 2)
                    else:
                        finish = min(finish, begin + FPS * 3)
                yield filename, begin, finish, speed, step, phase['first_frame']
            begin = finish
        capture.release()


def map_overlay(draw, route, history, obstacle):
    bounds = (929, 468, 1241, 632)
    draw.rounded_rectangle(bounds, radius=12, fill='#101e2b', outline='#43566a', width=1)
    draw.text((947, 481), 'МАРШРУТ', fill=WHITE, font=font(13, 'mono'))
    draw.line((1065, 490, 1084, 490), fill='#5773a1', width=2)
    draw.text((1090, 483), 'план', fill=PALE, font=font(11))
    draw.line((1134, 490, 1153, 490), fill=MINT, width=2)
    draw.text((1159, 483), 'проехал', fill=PALE, font=font(11))

    def point(x, y):
        return (int(951 + (x + 2.2) * 18.6), int(555 - y * 12.5))

    draw.rectangle((*point(-2.2, 4.25), *point(12, -4.25)), outline='#374b5c')
    for x, y in ((5.10, .45), (7.60, .45), (6.55, 3.45)):
        draw.rectangle((*point(x - 1.13, y + .45), *point(x + 1.13, y - .45)), fill='#455a6e')
    if obstacle:
        draw.rectangle((*point(6.38, -2.04), *point(7.02, -2.74)), fill=ORANGE)
    if len(route) > 1:
        draw.line([point(*p) for p in route], fill='#7893b9', width=2)
    if len(history) > 1:
        draw.line([point(*p) for p in history], fill=MINT, width=2)
    for x, y, label in ((0, 0, '01'), (2.8, -2.42, '03'), (10.15, -2.36, 'B')):
        px, py = point(x, y)
        draw.ellipse((px - 4, py - 4, px + 4, py + 4), outline=WHITE)
        draw.text((px + 6, py - 7), label, fill=WHITE, font=font(11, 'mono'))
    if history:
        px, py = point(*history[-1])
        draw.ellipse((px - 4, py - 4, px + 4, py + 4), fill=MINT, outline=INK)


def annotate_tag(frame):
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    if hasattr(aruco, 'ArucoDetector'):
        corners, ids, _ = aruco.ArucoDetector(dictionary).detectMarkers(frame)
    else:
        corners, ids, _ = aruco.detectMarkers(frame, dictionary)
    if ids is not None and 3 in ids:
        index = int(np.flatnonzero(ids.ravel() == 3)[0])
        outline = np.round(corners[index][0]).astype(np.int32)
        cv2.polylines(frame, [outline], True, (220, 236, 120), 3, cv2.LINE_AA)
        x, y = outline.min(axis=0)
        cv2.putText(frame, '03', (x, max(24, y - 10)), cv2.FONT_HERSHEY_DUPLEX, .9,
                    (220, 236, 120), 2, cv2.LINE_AA)


@lru_cache(maxsize=1)
def gradient():
    alpha = np.zeros((HEIGHT, WIDTH, 4), dtype=np.uint8)
    alpha[:, :, :3] = (6, 14, 22)
    for y in range(HEIGHT):
        alpha[y, :, 3] = max(0, round(165 * (1 - y / 123)), round(237 * ((y - 365) / 355) ** 2)
                             if y > 365 else 0)
    return Image.fromarray(alpha, 'RGBA')


def overlay(frame, state, seconds, route, history, barrier):
    frame = cv2.resize(frame, (WIDTH, HEIGHT), interpolation=cv2.INTER_CUBIC)
    if state['phase'] == 'IDENTIFYING':
        annotate_tag(frame)
    base = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)).convert('RGBA')
    out = Image.alpha_composite(base, gradient())
    draw = ImageDraw.Draw(out)
    draw.rectangle((38, 37, 45, 70), fill=MINT)
    draw.text((58, 39), 'СКЛАДСКОЙ РОБОТ', font=font(24, 'bold'), fill=WHITE)
    draw.rounded_rectangle((995, 37, 1241, 75), radius=9, fill=INK, outline='#466075')
    draw.ellipse((1011, 53, 1020, 62), fill=MINT)
    draw.text((1032, 50), f'Gazebo    {int(seconds)//60:02}:{int(seconds)%60:02}',
              font=font(14, 'mono'), fill=WHITE)

    section, title, caption = PHASES[state['phase']]
    if state['phase'] == 'DOCKED' and not state['cargo']:
        section = 0
        title, caption = 'Робот ждёт задания', 'Станция 01'
    draw.text((39, 532), title, font=font(43, 'bold'), fill=WHITE)
    draw.text((43, 592), caption, font=font(19), fill=PALE)
    if section == 3:
        map_overlay(draw, route, history, barrier)

    for i, label in enumerate(SECTIONS):
        x = 43 + i * 199
        color = MINT if i == section else ('#9cb6c5' if i < section else '#668093')
        draw.rounded_rectangle((x, 651, x + 181, 655), radius=2, fill=color)
        draw.text((x, 666), label, font=font(16, 'bold' if i == section else 'regular'), fill=color)
    return out.convert('RGB')


def cover(image, directory):
    base = image.convert('RGBA')
    # Keep the lift interface and pallet readable in the repository thumbnail.
    shade = np.zeros((HEIGHT, WIDTH, 4), dtype=np.uint8)
    shade[:, :, :3] = (5, 14, 24)
    for x in range(WIDTH):
        shade[:, x, 3] = round(227 * max(0.0, 1 - x / 800) ** 1.05)
    base = Image.alpha_composite(base, Image.fromarray(shade, 'RGBA'))
    painter = ImageDraw.Draw(base)
    painter.rectangle((63, 117, 129, 123), fill=MINT)
    painter.text((62, 153), 'СКЛАДСКОЙ', font=font(62, 'bold'), fill=WHITE)
    painter.text((62, 222), 'РОБОТ', font=font(77, 'bold'), fill=WHITE)
    painter.text((67, 352), 'Команды через локальный ИИ', font=font(25), fill=WHITE)
    painter.text((67, 404), 'ROS 2 Jazzy  /  Gazebo Harmonic', font=font(15, 'mono'), fill=MINT)
    base.convert('RGB').save(directory / 'cover.jpg', quality=94, optimize=True)
    return base.convert('RGB')


def terminal(frame, seconds):
    base = Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)).convert('RGBA')
    background = Image.alpha_composite(base, gradient())
    draw = ImageDraw.Draw(background)
    draw.rectangle((38, 37, 45, 70), fill=MINT)
    draw.text((58, 39), 'СКЛАДСКОЙ РОБОТ', font=font(24, 'bold'), fill=WHITE)
    draw.rounded_rectangle((47, 489, 1233, 675), radius=16, fill=INK, outline='#577185', width=2)
    draw.text((76, 512), 'Терминал', fill=PALE, font=font(20, 'bold'))
    draw.text((1205, 512), 'Локальная модель Qwen3', fill=PALE, font=font(18), anchor='ra')
    draw.line((76, 551, 1205, 551), fill='#32485a', width=1)
    typed = COMMAND[:max(0, int((seconds - .20) * 34))]
    accepted = seconds > .42 + len(COMMAND) / 34
    draw.text((77, 572), '$', fill=MINT, font=font(23, 'mono'))
    draw.text((108, 572), typed, fill=WHITE, font=font(23, 'mono'))
    if not accepted and (not typed or len(typed) < len(COMMAND) or int(seconds * 6) % 2 == 0):
        cursor = 108 + draw.textlength(typed, font=font(23, 'mono'))
        draw.rectangle((cursor + 3, 575, cursor + 12, 598), fill=MINT)
    if accepted:
        draw.text((77, 627), 'ИИ распознал: груз № 03 → зона B.', fill=MINT, font=font(20))
    return background.convert('RGB')


def command_preview(playlist, paint, initial_frame, output):
    # Короткий монтаж оставляет в кадре старт с базы, подъём и объезд.
    shots = {
        'TO_PICKUP': (0.0, 7.0, 2.5),
        'ALIGNING': (7.5, 11.0, 2.2),
        'LIFTING': (0.0, 2.8, 1.25),
        'IN_TRANSIT': (5.0, 18.5, 3.25),
        'UNLOADING': (0.0, 2.6, 1.65),
        'DELIVERED': (0.0, 1.2, 1.0),
    }
    rate = 15
    ffmpeg = [
        'ffmpeg', '-y', '-loglevel', 'error', '-filter_complex_threads', '1',
        '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{WIDTH}x{HEIGHT}', '-r', str(rate), '-i', '-',
        '-filter_complex', '[0:v]scale=960:-1:flags=lanczos,split[a][b];'
        '[a]palettegen=max_colors=164[p];[b][p]paletteuse=dither=bayer:bayer_scale=4',
        '-loop', '0', str(output),
    ]
    with subprocess.Popen(ffmpeg, stdin=subprocess.PIPE) as writer:
        for index in range(round(TERMINAL_SECONDS * rate)):
            writer.stdin.write(terminal(initial_frame, index / rate).tobytes())
        for filename, first, last, _, state, base_index in playlist:
            if state['phase'] not in shots:
                continue
            lower, upper, speed = shots[state['phase']]
            lower = min(last - 1, first + round(lower * FPS))
            upper = min(last, first + round(upper * FPS))
            capture = cv2.VideoCapture(str(filename))
            capture.set(cv2.CAP_PROP_POS_FRAMES, lower)
            stride = speed * FPS / rate
            next_frame = float(lower)
            for index in range(lower, upper):
                ok, frame = capture.read()
                if not ok:
                    break
                if index >= round(next_frame):
                    writer.stdin.write(paint(frame, state, (base_index + index) / FPS).tobytes())
                    next_frame += stride
            capture.release()
        writer.stdin.close()
        if writer.wait():
            raise RuntimeError('Не удалось собрать GIF')


def main():
    cv2.setNumThreads(2)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    phases = json.loads((args.capture / 'phases.json').read_text(encoding='utf-8'))
    telemetry = json.loads((args.capture / 'route.json').read_text(encoding='utf-8'))
    samples = telemetry['robot']
    robot_times = [item[0] for item in samples]
    plans = telemetry['plans']
    plan_times = [item[0] for item in plans]
    obstacle = next(item['sim_time'] for item in phases if item['phase'] == 'AISLE_OBSTACLE')
    start = next(item['sim_time'] for item in phases if item['phase'] == 'TO_PICKUP')
    playlist = list(clips(phases, args.capture))
    dock = playlist[0]
    cap = cv2.VideoCapture(str(dock[0]))
    cap.set(cv2.CAP_PROP_POS_FRAMES, dock[1])
    ok, initial_frame = cap.read()
    cap.release()
    if not ok:
        raise RuntimeError('Не удалось прочитать кадр с зарядной станции')
    lifted = next(clip for clip in playlist if clip[4]['phase'] == 'CARGO_SECURED')
    cap = cv2.VideoCapture(str(lifted[0]))
    cap.set(cv2.CAP_PROP_POS_FRAMES, lifted[1] + min(12, lifted[2] - lifted[1] - 1))
    ok, frame = cap.read()
    cap.release()
    if not ok:
        raise RuntimeError('В записи нет кадра с поднятой тележкой')
    hero = Image.fromarray(cv2.cvtColor(cv2.resize(frame, (WIDTH, HEIGHT)), cv2.COLOR_BGR2RGB))
    slate = cover(hero, args.output)
    def paint(frame, state, now):
        end = bisect_right(robot_times, now)
        tracked = [item[1:] for item in samples[max(0, end - 190):end]]
        plan_index = bisect_right(plan_times, now) - 1
        route = plans[plan_index][1] if plan_index >= 0 and state['phase'] == 'IN_TRANSIT' else []
        return overlay(frame, state, max(0, now - start), route, tracked, now >= obstacle)

    command_preview(playlist, paint, initial_frame, args.output / 'demo.gif')

    ffmpeg = [
        'ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
        '-s', f'{WIDTH}x{HEIGHT}', '-r', str(FPS), '-i', '-', '-an', '-c:v', 'libx264',
        '-crf', '21', '-preset', 'fast', '-threads', '3', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
        str(args.output / 'warehouse-delivery.mp4'),
    ]
    with subprocess.Popen(ffmpeg, stdin=subprocess.PIPE) as writer:
        for _ in range(round(1.75 * FPS)):
            writer.stdin.write(slate.tobytes())
        for index in range(round(TERMINAL_SECONDS * FPS)):
            writer.stdin.write(terminal(initial_frame, index / FPS).tobytes())
        for filename, first, last, speed, state, base_index in playlist:
            print(f"{PHASES[state['phase']][1]} — {last - first} кадр., ×{speed}", flush=True)
            cap = cv2.VideoCapture(str(filename))
            cap.set(cv2.CAP_PROP_POS_FRAMES, first)
            for index in range(first, last):
                ok, frame = cap.read()
                if not ok:
                    break
                if (index - first) % speed:
                    continue
                final = paint(frame, state, (base_index + index) / FPS)
                writer.stdin.write(final.tobytes())
            cap.release()
        writer.stdin.close()
        if writer.wait():
            raise RuntimeError('Не удалось собрать видео')


if __name__ == '__main__':
    main()
