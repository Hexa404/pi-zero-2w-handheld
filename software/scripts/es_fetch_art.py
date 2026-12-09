#!/usr/bin/env python3
"""Fetch EmulationStation boxart thumbnails from libretro-thumbnails safely.

Matches ROM filenames across RetroPie systems, resizes images to <=400px wide
to save Pi Zero 2 W GPU VRAM, and preserves existing playcount/lastplayed data.
"""

import argparse
import difflib
import json
import os
import re
import subprocess
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

ROMS_ROOT = "/home/pi/RetroPie/roms"
GAMELIST_ROOT = "/home/pi/.emulationstation/gamelists"
IMAGES_ROOT = "/home/pi/.emulationstation/downloaded_images"

SYSTEM_REPOS = {
    "psx": "Sony_-_PlayStation",
    "gba": "Nintendo_-_Game_Boy_Advance",
    "gbc": "Nintendo_-_Game_Boy_Color",
    "gb": "Nintendo_-_Game_Boy",
    "snes": "Nintendo_-_Super_Nintendo_Entertainment_System",
    "nes": "Nintendo_-_Nintendo_Entertainment_System",
    "megadrive": "Sega_-_Mega_Drive_-_Genesis",
    "n64": "Nintendo_-_Nintendo_64",
    "psp": "Sony_-_PlayStation_Portable",
}

VALID_EXTS = {
    "psx": {".cue", ".chd", ".pbp", ".m3u"},
    "ports": {".sh"},
}

PORT_EXPLICIT_URLS = {
    "Doom.sh": "https://raw.githubusercontent.com/libretro-thumbnails/DOOM/master/Named_Boxarts/Doom%20(v1.2).png",
    "Freedoom - Phase I.sh": "https://raw.githubusercontent.com/libretro-thumbnails/DOOM/master/Named_Boxarts/Doom%20(v1.2).png",
    "Freedoom - Phase II.sh": "https://raw.githubusercontent.com/libretro-thumbnails/DOOM/master/Named_Boxarts/Doom%20II%20(v1.9).png",
    "Cave Story.sh": "https://raw.githubusercontent.com/libretro-thumbnails/Cave_Story/master/Named_Boxarts/Cave%20Story%20(En).png",
    "Quake III Arena.sh": "https://raw.githubusercontent.com/libretro-thumbnails/Quake/master/Named_Boxarts/Quake%20(2021%20re-release).png",
}


def strip_tags(name: str) -> str:
    """Normalize ROM title by removing bracketed tags and punctuation."""
    base = os.path.splitext(name)[0]
    base = re.sub(r"\[[^\]]*\]", " ", base)
    base = re.sub(r"\([^\)]*\)", " ", base)
    base = re.sub(r"[^a-zA-Z0-9]+", " ", base)
    return " ".join(base.lower().split())


def fetch_json(url: str) -> dict:
    req = urllib.request.Request(url, headers={"User-Agent": "retropie-art-fetcher"})
    with urllib.request.urlopen(req, timeout=25) as resp:
        return json.loads(resp.read().decode("utf-8"))


def list_github_pngs(repo: str, folder: str = "Named_Boxarts") -> list:
    top = fetch_json(f"https://api.github.com/repos/libretro-thumbnails/{repo}/git/trees/master")
    for item in top.get("tree", []):
        if item.get("path") == folder:
            sub = fetch_json(item["url"])
            return [x["path"] for x in sub.get("tree", []) if x["path"].lower().endswith(".png")]
    return []


def pick_best_art(rom_filename: str, candidates: list) -> str:
    """Pick closest matching PNG filename from libretro-thumbnails."""
    stem = os.path.splitext(rom_filename)[0]
    exact = f"{stem}.png"
    if exact in candidates:
        return exact

    norm_target = strip_tags(rom_filename)
    region_hint = "(usa)" if "(usa)" in rom_filename.lower() else "(europe)" if "(e" in rom_filename.lower() else ""

    best_name = ""
    best_score = -1.0
    for cand in candidates:
        norm_cand = strip_tags(cand)
        if not norm_cand:
            continue
        score = difflib.SequenceMatcher(None, norm_target, norm_cand).ratio()
        if norm_cand == norm_target:
            score += 0.35
        elif norm_target in norm_cand or norm_cand in norm_target:
            score += 0.15
        if region_hint and region_hint in cand.lower():
            score += 0.12
        elif "(usa)" in cand.lower():
            score += 0.05
        if score > best_score:
            best_score = score
            best_name = cand

    return best_name if best_score >= 0.72 else ""


def download_and_resize(url: str, dest_path: str) -> bool:
    """Download PNG (following Git symlinks) and downscale to <=400px width."""
    os.makedirs(os.path.dirname(dest_path), exist_ok=True)
    tmp_path = dest_path + ".tmp.png"
    try:
        cur_url = url
        raw = b""
        for _ in range(3):
            req = urllib.request.Request(cur_url, headers={"User-Agent": "retropie-art-fetcher"})
            with urllib.request.urlopen(req, timeout=25) as resp:
                raw = resp.read()
            if raw.startswith(b"\x89PNG"):
                break
            # GitHub raw serves git symlinks as tiny UTF-8 relative path text.
            if len(raw) < 300:
                target = raw.decode("utf-8", errors="ignore").strip()
                if target.lower().endswith(".png"):
                    base_dir = cur_url.rsplit("/", 1)[0] + "/"
                    parts = [urllib.parse.quote(p) for p in target.split("/")]
                    cur_url = urllib.parse.urljoin(base_dir, "/".join(parts))
                    continue
            raise RuntimeError("Response is not a valid PNG")

        if not raw.startswith(b"\x89PNG"):
            raise RuntimeError("Target is not a valid PNG")

        with open(tmp_path, "wb") as out:
            out.write(raw)

        res = subprocess.run(
            [
                "ffmpeg",
                "-y",
                "-loglevel",
                "error",
                "-i",
                tmp_path,
                "-vf",
                "scale='min(400,iw)':-1",
                dest_path,
            ],
            stdin=subprocess.DEVNULL,
            check=False,
        )
        if res.returncode == 0 and os.path.exists(dest_path):
            return True
    except Exception as exc:
        print(f"  warn: download failed ({url}): {exc}")
    finally:
        if os.path.exists(tmp_path):
            os.unlink(tmp_path)
    return False


def create_youtube_badge(dest_path: str) -> bool:
    """Render a clean 400x260 YouTube preview card via ffmpeg drawbox."""
    os.makedirs(os.path.dirname(dest_path), exist_ok=True)
    vf = (
        "drawbox=x=110:y=65:w=180:h=130:color=#ef4444:t=fill,"
        "drawbox=x=185:y=102:w=10:h=56:color=white:t=fill,"
        "drawbox=x=195:y=110:w=12:h=40:color=white:t=fill,"
        "drawbox=x=207:y=118:w=12:h=24:color=white:t=fill,"
        "drawbox=x=219:y=124:w=10:h=12:color=white:t=fill"
    )
    res = subprocess.run(
        [
            "ffmpeg",
            "-y",
            "-loglevel",
            "error",
            "-f",
            "lavfi",
            "-i",
            "color=c=#18181b:s=400x260:d=1",
            "-frames:v",
            "1",
            "-vf",
            vf,
            dest_path,
        ],
        stdin=subprocess.DEVNULL,
        check=False,
    )
    return res.returncode == 0


def load_gamelist(xml_path: str):
    if os.path.exists(xml_path):
        tree = ET.parse(xml_path)
        return tree, tree.getroot()
    root = ET.Element("gameList")
    return ET.ElementTree(root), root


def indent_xml(elem: ET.Element, level: int = 0) -> None:
    i = "\n" + level * "\t"
    if len(elem):
        if not elem.text or not elem.text.strip():
            elem.text = i + "\t"
        for child in elem:
            indent_xml(child, level + 1)
        if not elem[-1].tail or not elem[-1].tail.strip():
            elem[-1].tail = i
    elif level and (not elem.tail or not elem.tail.strip()):
        elem.tail = i


def update_gamelist_entry(root: ET.Element, rel_path: str, rom_name: str, img_path: str) -> None:
    for game in root.findall("game"):
        p = game.find("path")
        if p is not None and p.text == rel_path:
            img_el = game.find("image")
            if img_el is None:
                img_el = ET.SubElement(game, "image")
            img_el.text = img_path
            return
    game = ET.SubElement(root, "game")
    ET.SubElement(game, "path").text = rel_path
    ET.SubElement(game, "name").text = rom_name
    ET.SubElement(game, "image").text = img_path


def process_system(sys_name: str) -> None:
    rom_dir = os.path.join(ROMS_ROOT, sys_name)
    if not os.path.isdir(rom_dir):
        return

    exts = VALID_EXTS.get(sys_name, {".zip", ".gba", ".gbc", ".gb", ".sfc", ".smc", ".nes", ".md", ".gen", ".bin", ".iso", ".cso", ".z64", ".n64"})
    roms = sorted(f for f in os.listdir(rom_dir) if os.path.isfile(os.path.join(rom_dir, f)) and os.path.splitext(f)[1].lower() in exts)
    if not roms:
        return

    xml_path = os.path.join(GAMELIST_ROOT, sys_name, "gamelist.xml")
    os.makedirs(os.path.dirname(xml_path), exist_ok=True)
    tree, root = load_gamelist(xml_path)

    # Remove stale entries whose ROM files no longer exist (e.g. Kodi.sh).
    for game in list(root.findall("game")):
        p = game.find("path")
        if p is not None and p.text:
            target = os.path.join(rom_dir, p.text.lstrip("./"))
            if not os.path.exists(target):
                root.remove(game)

    img_dir = os.path.join(IMAGES_ROOT, sys_name)
    candidates = []
    repo = SYSTEM_REPOS.get(sys_name)
    if repo:
        candidates = list_github_pngs(repo, "Named_Boxarts")

    for rom in roms:
        stem = os.path.splitext(rom)[0]
        dest_img = os.path.join(img_dir, f"{stem}-image.png")
        ok = os.path.exists(dest_img)

        if not ok:
            if sys_name == "ports":
                if rom == "YouTube.sh":
                    ok = create_youtube_badge(dest_img)
                elif rom in PORT_EXPLICIT_URLS:
                    ok = download_and_resize(PORT_EXPLICIT_URLS[rom], dest_img)
            elif repo and candidates:
                matched = pick_best_art(rom, candidates)
                if matched:
                    enc = urllib.parse.quote(matched)
                    url = f"https://raw.githubusercontent.com/libretro-thumbnails/{repo}/master/Named_Boxarts/{enc}"
                    ok = download_and_resize(url, dest_img)
                    print(f"[{sys_name}] {rom} -> {matched} ({'OK' if ok else 'FAIL'})")
                else:
                    print(f"[{sys_name}] {rom} -> no close boxart match")

        if ok:
            update_gamelist_entry(root, f"./{rom}", stem, dest_img)

    indent_xml(root)
    tree.write(xml_path, encoding="utf-8", xml_declaration=True)


def main() -> int:
    parser = argparse.ArgumentParser(description="Fetch RetroPie EmulationStation boxart")
    parser.add_argument("systems", nargs="*", help="Systems to scan (default: all non-empty ROM folders)")
    args = parser.parse_args()

    targets = args.systems or [s for s in list(SYSTEM_REPOS.keys()) + ["ports"] if os.path.isdir(os.path.join(ROMS_ROOT, s))]
    for s in targets:
        process_system(s)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
