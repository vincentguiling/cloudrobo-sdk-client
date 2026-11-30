"""Generate a self-signed TLS certificate for the teleop gateway (HTTPS/WebXR).

WebXR requires a secure context; when the headset accesses the gateway by
LAN IP you must serve HTTPS. This helper creates a self-signed cert/key pair
whose SAN covers localhost plus the given IPs.

    cloudrobo r2c teleop cert --ip 192.168.1.100 [--ip ...] [--out-dir .]

Equivalent usage without the subcommand:

    python -m cloudrobo_r2c.teleop.tools.make_cert --ip 192.168.1.100

Then start the gateway:

    cloudrobo r2c teleop gateway --port 8000 \
        --ssl-cert server_cert.pem --ssl-key server_key.pem
"""

from __future__ import annotations

import argparse
import datetime
import ipaddress
import sys
from pathlib import Path


_UNUSABLE_IPS = {"0.0.0.0", "255.255.255.255"}


def _san_names(ips: list[str], extra_dns: list[str]) -> list[str]:
    names = ["localhost", "127.0.0.1", "::1"] + extra_dns + ips
    out: list[str] = []
    for n in names:
        n = n.strip()
        if not n or n in out:
            continue
        if n in _UNUSABLE_IPS:
            print(
                f"[cert] warning: {n} is a wildcard/listen address, not a reachable "
                f"address — skipped. Use the headset-visible LAN IP (or --all-local-ips), "
                "or use `adb reverse` + http://localhost instead.",
                file=sys.stderr,
            )
            continue
        out.append(n)
    return out


def local_ipv4_addresses() -> list[str]:
    """Best-effort collection of this host's non-loopback IPv4 addresses."""
    import socket

    ips: list[str] = []
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip not in ips and not ip.startswith("127."):
                ips.append(ip)
    except OSError:
        pass
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            # no packet is actually sent; this reveals the primary interface IP
            sock.connect(("8.8.8.8", 53))
            ip = sock.getsockname()[0]
            if ip not in ips and not ip.startswith("127."):
                ips.append(ip)
        finally:
            sock.close()
    except OSError:
        pass
    return ips


def generate(
    ips: list[str],
    *,
    dns: list[str] | None = None,
    days: int = 365,
    out_dir: str = ".",
    common_name: str = "teleop-gateway",
) -> tuple[Path, Path]:
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import rsa
    from cryptography.x509.oid import NameOID

    key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    subject = issuer = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, common_name)])
    san_entries: list[x509.GeneralName] = []
    for n in _san_names(ips, dns or []):
        try:
            san_entries.append(x509.IPAddress(ipaddress.ip_address(n)))
        except ValueError:
            san_entries.append(x509.DNSName(n))
    now = datetime.datetime.now(datetime.timezone.utc)
    cert = (
        x509.CertificateBuilder()
        .subject_name(subject)
        .issuer_name(issuer)
        .public_key(key.public_key())
        .serial_number(x509.random_serial_number())
        .not_valid_before(now - datetime.timedelta(days=1))
        .not_valid_after(now + datetime.timedelta(days=days))
        .add_extension(x509.SubjectAlternativeName(san_entries), critical=False)
        .sign(key, hashes.SHA256())
    )
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    cert_path = out / "server_cert.pem"
    key_path = out / "server_key.pem"
    cert_path.write_bytes(cert.public_bytes(serialization.Encoding.PEM))
    key_path.write_bytes(
        key.private_bytes(
            serialization.Encoding.PEM,
            serialization.PrivateFormat.TraditionalOpenSSL,
            serialization.NoEncryption(),
        )
    )
    return cert_path, key_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Generate a self-signed cert for `cloudrobo r2c teleop gateway --ssl-cert`."
    )
    parser.add_argument("--ip", action="append", default=[],
                        help="LAN IP of the gateway host (repeatable); default 127.0.0.1")
    parser.add_argument("--all-local-ips", action="store_true",
                        help="also add every non-loopback IPv4 address of this host to the SAN")
    parser.add_argument("--dns", action="append", default=[],
                        help="extra DNS names for the SAN (repeatable)")
    parser.add_argument("--days", type=int, default=365)
    parser.add_argument("--out-dir", default=".")
    parser.add_argument("--common-name", default="teleop-gateway")
    args = parser.parse_args(argv)
    ips = list(args.ip)
    if args.all_local_ips:
        ips.extend(local_ipv4_addresses())
    ips = ips or ["127.0.0.1"]
    cert_path, key_path = generate(
        ips, dns=args.dns, days=args.days, out_dir=args.out_dir,
        common_name=args.common_name,
    )
    print(f"[cert] self-signed certificate written: {cert_path}")
    print(f"[cert] private key written: {key_path}")
    print(
        "[cert] start the gateway with:\n"
        f"  cloudrobo r2c teleop gateway --port 8000 "
        f"--ssl-cert {cert_path} --ssl-key {key_path}"
    )
    print(
        "[cert] headsets must trust (or click through) this certificate; "
        "add the LAN IP of this machine to --ip for IP-based access."
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())