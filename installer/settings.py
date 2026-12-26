#!/usr/bin/env python3
"""Reads and edits dLidar's settings file for install.sh. Standard library only.

  settings.py get FILE SECTION KEY DEFAULT   print a value (DEFAULT if left out)
  settings.py name-ok NAME                   exit 1 with the rule if NAME is not a [phone] name
  settings.py with-name FILE NAME            print FILE with [phone] name = NAME

Only the name's line changes; comments and every other line stay as they are.
"""
import json
import re
import sys
import tomllib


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


def main(argv):
    if len(argv) == 5 and argv[0] == "get":
        try:
            with open(argv[1], "rb") as f:
                value = tomllib.load(f).get(argv[2], {}).get(argv[3], argv[4])
        except (tomllib.TOMLDecodeError, UnicodeDecodeError) as e:
            sys.exit(f"{argv[1]}: {e}")
        print(value)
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
