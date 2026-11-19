# download satellite tiles around a launch site, so the web UI map works offline.
#   python3 webui/fetch_tiles.py <lat> <lon> [--km 2]
# imagery: USGS The National Map (USGSImageryOnly), public domain, US only.
# writes webui/tiles/{z}/{x}/{y}.jpg, zoom 13 to 16 (USGS has no 17 in places). run once per site, with internet, then commit the tiles.
# about 120 tiles / ~3 MB per site at the default 2 km.
import math, pathlib, sys, time, urllib.request

URL = "https://basemap.nationalmap.gov/arcgis/rest/services/USGSImageryOnly/MapServer/tile/{z}/{y}/{x}"
ZMIN, ZMAX = 13, 16          # keep ZMAX in step with the map's zoom cap in simple.html
OUT = pathlib.Path(__file__).with_name("tiles")
PAUSE_S = 0.05               # be polite to the server

def tile(lat, lon, z):
    n = 2 ** z
    x = (lon + 180) / 360 * n
    lr = math.radians(lat)
    y = (1 - math.log(math.tan(lr) + 1 / math.cos(lr)) / math.pi) / 2 * n
    return int(x), int(y)

def main():
    args = sys.argv[1:]
    km = 2.0
    if "--km" in args:
        i = args.index("--km"); km = float(args[i + 1]); del args[i:i + 2]
    if len(args) != 2: sys.exit(__doc__ or "usage: fetch_tiles.py <lat> <lon> [--km 2]")
    lat, lon = float(args[0]), float(args[1])
    dlat = km / 111.195
    dlon = km / (111.195 * math.cos(math.radians(lat)))
    jobs = []
    for z in range(ZMIN, ZMAX + 1):
        x0, y0 = tile(lat + dlat, lon - dlon, z)   # north-west corner
        x1, y1 = tile(lat - dlat, lon + dlon, z)   # south-east corner
        jobs += [(z, x, y) for x in range(x0, x1 + 1) for y in range(y0, y1 + 1)]
    todo = [j for j in jobs if not (OUT / str(j[0]) / str(j[1]) / f"{j[2]}.jpg").is_file()]
    print(f"{len(jobs)} tiles in {km} km around {lat}, {lon}; {len(todo)} to download")
    got = fail = 0
    for z, x, y in todo:
        f = OUT / str(z) / str(x) / f"{y}.jpg"
        try:
            req = urllib.request.Request(URL.format(z=z, x=x, y=y), headers={"User-Agent": "dragon-ground-ui/1"})
            data = urllib.request.urlopen(req, timeout=20).read()
            if not data.startswith(b"\xff\xd8"): raise ValueError("not a jpeg")
            f.parent.mkdir(parents=True, exist_ok=True)
            f.write_bytes(data)
            got += 1
        except Exception as e:
            fail += 1
            print(f"  {z}/{x}/{y}: {e}")
        if (got + fail) % 50 == 0: print(f"  {got + fail}/{len(todo)}")
        time.sleep(PAUSE_S)
    print(f"done: {got} downloaded, {fail} failed. tiles in {OUT}")

if __name__ == "__main__":
    main()
