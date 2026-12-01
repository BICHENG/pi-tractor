#!/usr/bin/env python3
import argparse
from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPConnection, HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import IPv4Address, IPv4Interface, IPv4Network
import json
from pathlib import Path
import re
import socket
import subprocess
import sys
from threading import Lock
import webbrowser


LOOPBACK = '127.0.0.1:18766'
PAGES_ORIGIN = 'https://bicheng.github.io'
PRIVATE_NETWORKS = tuple(IPv4Network(net) for net in ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16'))
SSH_PORT = 22
WEBUI_PORT = 8766
PROBE_TIMEOUT = 0.45
MAC_FORMAT = re.compile(r'[0-9a-f]{12}', re.IGNORECASE)
WINDOWS_INTERFACES = r'''
[Console]::OutputEncoding = [Text.UTF8Encoding]::new()
$rows = foreach ($nic in [Net.NetworkInformation.NetworkInterface]::GetAllNetworkInterfaces()) {
    if ($nic.OperationalStatus -ne 'Up' -or $nic.NetworkInterfaceType -in ('Loopback', 'Tunnel', 'Ppp')) { continue }
    foreach ($entry in $nic.GetIPProperties().UnicastAddresses) {
        if ($entry.Address.AddressFamily -eq 'InterNetwork') {
            "$($entry.Address)/$($entry.IPv4Mask)"
        }
    }
}
ConvertTo-Json -Compress -InputObject @($rows)
'''


def command(*args):
    return subprocess.run(args, check=True, capture_output=True, encoding='utf-8', errors='replace', timeout=6).stdout


def connected_interfaces():
    if sys.platform == 'win32':
        for address in json.loads(command('powershell.exe', '-NoProfile', '-NonInteractive', '-Command', WINDOWS_INTERFACES)):
            yield IPv4Interface(address)
    elif sys.platform.startswith('linux'):
        for link in json.loads(command('ip', '-j', '-4', 'addr', 'show', 'up', 'scope', 'global')):
            for address in link['addr_info']:
                yield IPv4Interface(f"{address['local']}/{address['prefixlen']}")
    else:
        raise OSError('Use the finder on Windows or Linux.')


def scan_targets(hint):
    interfaces = [
        interface for interface in connected_interfaces()
        if interface.network.prefixlen < 32
        and any(interface.network.subnet_of(private) for private in PRIVATE_NETWORKS)
    ]
    if not interfaces:
        raise OSError('No connected private IPv4 network.')
    own_addresses = {interface.ip for interface in interfaces}
    networks = {IPv4Network(f'{item.ip}/{max(item.network.prefixlen, 24)}', strict=False) for item in interfaces}
    if len(networks) > 4:
        raise OSError('Connect to the board network and disconnect unused adapters.')
    addresses = {address for network in networks for address in network.hosts()} - own_addresses
    if hint is not None:
        reachable = any(
            hint in entry.network
            and (entry.network.prefixlen == 31 or hint not in (entry.network.network_address, entry.network.broadcast_address))
            for entry in interfaces
        )
        if hint in own_addresses or not reachable:
            raise ValueError('Enter an IPv4 address on a directly connected private network.')
        addresses.add(hint)
    return sorted(networks), sorted(addresses, key=lambda address: (address != hint, address))


def webui_replies(host):
    connection = HTTPConnection(host, WEBUI_PORT, timeout=PROBE_TIMEOUT)
    try:
        connection.request('GET', '/', headers={'Connection': 'close'})
        with connection.getresponse() as response:
            return response.status == 200 and '<title>A733 底盘</title>'.encode() in response.read(2048)
    except (OSError, HTTPException):
        return False
    finally:
        connection.close()


def ssh_banner(host):
    try:
        with socket.create_connection((host, SSH_PORT), timeout=PROBE_TIMEOUT) as connection:
            with connection.makefile('rb') as stream:
                line = stream.readline(256).rstrip(b'\r\n')
        if re.fullmatch(rb'SSH-(?:2\.0|1\.99)-[ -~]{1,235}', line):
            return line.decode('ascii')
    except OSError:
        pass
    return ''


def probe(address):
    host = str(address)
    return host, webui_replies(host), ssh_banner(host)


def mac_address(value):
    compact = value.replace('-', '').replace(':', '')
    if not MAC_FORMAT.fullmatch(compact) or compact.lower() in ('000000000000', 'ffffffffffff'):
        raise ValueError('Enter a six-byte MAC address.')
    return bytes.fromhex(compact).hex(':')


def neighbours():
    try:
        if sys.platform == 'win32':
            table = command('arp.exe', '-a')
            rows = re.findall(
                r'^[ \t]*((?:\d{1,3}\.){3}\d{1,3})[ \t]+((?:[0-9a-f]{2}-){5}[0-9a-f]{2})(?=[ \t])',
                table, re.MULTILINE | re.IGNORECASE,
            )
        else:
            table = json.loads(command('ip', '-j', 'neigh', 'show'))
            rows = [(row['dst'], row['lladdr']) for row in table if row.get('lladdr')]
    except (OSError, subprocess.SubprocessError, ValueError):
        return {}
    result = {}
    for ip, mac in rows:
        try:
            result[ip] = mac_address(mac)
        except ValueError:
            continue
    return result


def search(last_ip='', last_mac=''):
    hint = IPv4Address(last_ip.strip()) if last_ip.strip() else None
    known_mac = mac_address(last_mac.strip()) if last_mac.strip() else None
    networks, addresses = scan_targets(hint)
    with ThreadPoolExecutor(max_workers=48) as pool:
        replies = [reply for reply in pool.map(probe, addresses) if reply[1] or reply[2]]
    found_macs = neighbours()
    results = []
    for host, webui, ssh in replies:
        mac = found_macs.get(host, '')
        known = bool(mac and mac == known_mac)
        previous = host == str(hint)
        results.append({'ip': host, 'webui': webui, 'ssh': ssh, 'mac': mac, 'known': known, 'previous': previous})
    results.sort(key=lambda item: (not item['webui'], not item['known'], not item['previous'], IPv4Address(item['ip'])))
    return {'networks': [str(network) for network in networks], 'count': len(addresses), 'devices': results}


class FinderHandler(BaseHTTPRequestHandler):
    timeout = 8
    scan_lock = Lock()

    def log_message(self, *_):
        pass

    def reply(self, status, body=b'', content_type='application/json; charset=utf-8'):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Vary', 'Origin')
        if self.headers.get('Origin') == PAGES_ORIGIN:
            self.send_header('Access-Control-Allow-Origin', PAGES_ORIGIN)
            self.send_header('Access-Control-Allow-Methods', 'POST')
            self.send_header('Access-Control-Allow-Headers', 'Content-Type')
            self.send_header('Access-Control-Allow-Private-Network', 'true')
        self.end_headers()
        self.wfile.write(body)

    def valid_host(self):
        return self.headers.get_all('Host') == [LOOPBACK]

    def valid_origin(self):
        return self.valid_host() and self.headers.get_all('Origin') in ([PAGES_ORIGIN], [f'http://{LOOPBACK}'])

    def do_GET(self):
        if self.valid_host() and self.path == '/':
            self.reply(200, self.server.page, 'text/html; charset=utf-8')
        else:
            self.reply(404)

    def do_OPTIONS(self):
        if self.path == '/scan' and self.valid_origin() and self.headers.get('Access-Control-Request-Method') == 'POST':
            self.reply(204)
        else:
            self.reply(403)

    def do_POST(self):
        if self.path != '/scan' or not self.valid_origin():
            self.reply(403)
            return
        length = self.headers.get('Content-Length', '')
        if (
            self.headers.get_content_type() != 'application/json' or self.headers.get('Transfer-Encoding')
            or not re.fullmatch(r'[0-9]{1,3}', length) or not 0 < int(length) <= 200
        ):
            self.reply(400, b'{"error":"input"}')
            return
        if not self.scan_lock.acquire(blocking=False):
            self.reply(409, b'{"error":"busy"}')
            return
        try:
            request = json.loads(self.rfile.read(int(length)))
            if not isinstance(request, dict):
                raise ValueError('Expected a JSON object')
            ip, mac = request.get('ip', ''), request.get('mac', '')
            if not isinstance(ip, str) or not isinstance(mac, str):
                raise ValueError('Expected strings')
            result = search(ip, mac)
        except ValueError:
            self.reply(400, b'{"error":"input"}')
            return
        except (OSError, subprocess.SubprocessError):
            self.reply(503, b'{"error":"network"}')
            return
        finally:
            self.scan_lock.release()
        self.reply(200, json.dumps(result).encode())


def serve():
    script = Path(__file__).resolve()
    page = script.with_name('index.html')
    if not page.is_file():
        page = script.parent.parent / 'docs/board-finder/index.html'
    try:
        with ThreadingHTTPServer(('127.0.0.1', 18766), FinderHandler) as server:
            server.page = page.read_bytes()
            url = f'http://{LOOPBACK}/'
            print(f'Board finder: {url}', flush=True)
            webbrowser.open(url)
            server.serve_forever()
    except KeyboardInterrupt:
        pass


def main():
    parser = argparse.ArgumentParser(description='Find Pi Tractor on a connected private LAN.')
    parser.add_argument('--ip', default='', help='last board IPv4 address')
    parser.add_argument('--mac', default='', help='known board MAC address')
    parser.add_argument('--web', action='store_true', help='open the local search page')
    args = parser.parse_args()
    try:
        if args.web:
            serve()
            return 0
        results = search(args.ip, args.mac)
    except (OSError, ValueError, subprocess.SubprocessError) as error:
        parser.exit(1, f'{error}\n')
    print('Searched:', ', '.join(results['networks']))
    if not results['devices']:
        print('No Pi Tractor WebUI or SSH service responded.')
    for device in results['devices']:
        label = 'Pi Tractor WebUI' if device['webui'] else 'Known board MAC' if device['known'] else 'SSH candidate'
        print(' | '.join(value for value in (device['ip'], label, device['mac'], device['ssh']) if value))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
