import re
import zipfile


import gzip
import shutil


num = r'[+-]?\d+(?:\.\d+)?'

lat_pattern = rf'lat="({num})"'
lon_pattern = rf'lon="({num})"'
el_pattern = rf'<ele>\s*({num})\s*</ele>'

with open("Software\\rfid\\gpxfile_original.gpx", "r") as file:
    lat = []
    long = []
    el = []

    for line in file:
        lat_match = re.search(lat_pattern, line)
        long_match = re.search(lon_pattern, line)
        el_match = re.search(el_pattern, line)

        if(lat_match):
            lat.append(lat_match.group(1))
        if(long_match):
            long.append(long_match.group(1))
        if(el_match):
            el.append(el_match.group(1))

with open("Software\\rfid\\gpx_file_stripped.txt", "w") as output:
    for i in range(len(lat)):
        #Doesn't include elevation, unnecessary?
        print(f"{lat[i]},{long[i]}", file=output)


with zipfile.ZipFile("Software\\rfid\\gpx_file_compressed.txt", "w", zipfile.ZIP_DEFLATED) as zipf:
    zipf.write("Software\\rfid\\gpx_file_stripped.txt")
