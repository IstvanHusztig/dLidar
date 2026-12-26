#!/usr/bin/env python3
"""Prints the Avahi service file that announces a scanner's recordings on the
network, the contract with programs that download them
(docs/recordings-download.md). Standard library only.

  announcement.py NAME     NAME: the station name, [phone] name of the settings
"""
import sys
from xml.sax.saxutils import escape

SERVICE = """<?xml version="1.0" standalone='no'?>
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

if __name__ == "__main__":
    if len(sys.argv) != 2 or not sys.argv[1]:
        sys.exit(__doc__)
    sys.stdout.write(SERVICE.format(name=escape(sys.argv[1])))
