#!/usr/bin/env python3
"""Publish argo.local on physical LAN interfaces without changing IP/hostname.

Runs on the Radxa host, using its existing Avahi D-Bus service. Per-interface
records follow DHCP changes; VPN, Docker and loopback addresses are excluded.
"""
import ipaddress
import json
from pathlib import Path
import signal
import subprocess
import sys

import dbus
from dbus.mainloop.glib import DBusGMainLoop
from gi.repository import GLib

NAME='argo.local'
SERVICE='org.freedesktop.Avahi'


def lan_addresses():
    result=[]
    output=subprocess.check_output(['ip','-j','-4','address','show','up'],timeout=3)
    for interface in json.loads(output):
        # Physical NICs only; never publish VPN/container routes to a phone.
        if not (Path('/sys/class/net')/interface['ifname']/'device').exists():continue
        for address in interface.get('addr_info',[]):
            value=ipaddress.ip_address(address['local'])
            if address.get('scope')=='global' and not value.is_link_local:
                result.append((interface['ifindex'],str(value)))
    return tuple(sorted(result))


class Publisher:
    def __init__(self):
        self.bus=dbus.SystemBus();self.group=None;self.addresses=None
    def update(self):
        try:
            addresses=lan_addresses()
            if self.group:
                state=int(self.group.GetState())
                if state in (3,4):
                    print('argo.local collision/publication failure; name was not changed.',flush=True)
                    sys.exit(1)
            if addresses==self.addresses:return True
            if self.group:self.group.Free();self.group=None
            if addresses:
                server=dbus.Interface(self.bus.get_object(SERVICE,'/'),SERVICE+'.Server')
                path=server.EntryGroupNew()
                self.group=dbus.Interface(self.bus.get_object(SERVICE,path),SERVICE+'.EntryGroup')
                for index,address in addresses:
                    # NO_REVERSE (16): preserve Avahi's original reverse DNS owner.
                    self.group.AddAddress(dbus.Int32(index),dbus.Int32(0),dbus.UInt32(16),NAME,address)
                self.group.Commit()
                print(NAME+' -> '+', '.join(address for _,address in addresses),flush=True)
            self.addresses=addresses
        except (dbus.DBusException,OSError,ValueError) as error:
            print('Name publication retry: '+str(error),flush=True)
            self.group=None;self.addresses=None
        return True
    def close(self):
        if self.group:
            try:self.group.Free()
            except dbus.DBusException:pass


def main():
    DBusGMainLoop(set_as_default=True)
    loop=GLib.MainLoop();publisher=Publisher()
    def stop(*_):loop.quit()
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    publisher.update();GLib.timeout_add_seconds(5,publisher.update)
    try:loop.run()
    finally:publisher.close()


if __name__=='__main__':main()
