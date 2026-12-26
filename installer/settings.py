#!/usr/bin/env python3
"""Reads and edits dLidar's settings file for install.sh. Standard library only.

  settings.py get FILE SECTION KEY DEFAULT   print a value (DEFAULT if left out)
  settings.py name-ok NAME                   exit 1 with the rule if NAME is not a [phone] name
  settings.py with-name FILE NAME            print FILE with [phone] name = NAME
  settings.py announcement FILE DEFAULT      print the Avahi service file that announces the recordings
                                             under [phone] name (DEFAULT if left out)

Only the name's line changes; comments and every other line stay as they are.
"""
import json
import re
import sys
import tomllib
from xml.sax.saxutils import escape


def name_error(name):
    """The rule of [phone] name (src/app/settings.cpp), or None if it holds."""
    if not 1 <= len(name) <= 20:
        return "the station name must be 1 to 20 characters"
    if any(not 0x20 <= ord(c) <= 0x7E for c in name):
        return "the station name must be printable ASCII characters only"
    return None


def with_name(text, name):
    line = "name = " + json.dumps(name)
    out, section, done = [], None, False
    for old in text.splitlines():
        header = re.match(r"\s*\[([^]]*)\]", old)
        if header:
            section = header.group(1).strip()
        if section == "phone" and re.match(r"\s*name\s*=", old):
            old, done = line, True
        out.append(old)
    if not done:
        at = next((i for i, l in enumerate(out) if re.match(r"\s*\[\s*phone\s*\]", l)), None)
        if at is None:
            out += ["", "[phone]", line]
        else:
            out.insert(at + 1, line)
    return "\n".join(out) + "\n"


def get(path, section, key, default):
    try:
        with open(path, "rb") as f:
            return tomllib.load(f).get(section, {}).get(key, default)
    except (tomllib.TOMLDecodeError, UnicodeDecodeError) as e:
        sys.exit(f"{path}: {e}")


# The contract with programs that download recordings: docs/recordings-download.md.
ANNOUNCEMENT = """<?xml version="1.0" standalone='no'?>
<!DOCTYPE service-group SYSTEM "avahi-service.dtd">
<!-- dLidar: programs on the network find the scanner and its recordings (SFTP).
     Written by dLidar's install.sh; the name is [phone] name of the settings. -->
<service-group>
  <name>{name}</name>
  <service>
    <type>_dlidar._tcp</type>
    <port>22</port>
    <txt-record>v=1</txt-record>
    <txt-record>path=PointCloudDump</txt-record>
  </service>
</service-group>
"""


def main(argv):
    if len(argv) == 5 and argv[0] == "get":
        print(get(*argv[1:]))
    elif len(argv) == 3 and argv[0] == "announcement":
        sys.stdout.write(ANNOUNCEMENT.format(name=escape(get(argv[1], "phone", "name", argv[2]))))
    elif len(argv) == 2 and argv[0] == "name-ok":
        error = name_error(argv[1])
        if error:
            sys.exit(error)
    elif len(argv) == 3 and argv[0] == "with-name":
        with open(argv[1], encoding="utf-8") as f:
            sys.stdout.write(with_name(f.read(), argv[2]))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main(sys.argv[1:])
