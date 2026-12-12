"""Generate a self-signed TLS certificate for the teleop gateway (HTTPS/WebXR).

WebXR requires a secure context; when the headset accesses the gateway by
LAN IP you must serve HTTPS. This helper creates a self-signed cert/key pair
whose SAN covers localhost plus the reachable IPs of this host.

    cloudrobo r2c teleop cert --all-local-ips [--ip 192.168.1.100] [--out-dir .]

If neither --ip nor --all-local-ips yields a reachable (non-loopback)
address, the tool automatically collects this host's IPv4 addresses, because
a certificate that only covers localhost cannot be used for IP-based access.

Inspect an existing certificate's SAN/validity:

    cloudrobo r2c teleop cert --inspect server_cert.pem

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


def _is_loopback(ip: str) -> bool:
    try:
        return ipaddress.ip_address(ip).is_loopback
    except ValueError:
        return False


def local_ipv4_addresses() -> list[str]:
    """Best-effort collection of this host's non-loopback IPv4 addresses."""
    import socket

    ips: list[str] = []

    def _add(ip: str) -> None:
        if (
            ip
            and ip not in ips
            and ip not in _UNUSABLE_IPS
            and not _is_loopback(ip)
            and not ip.startswith("255.")
            and not ip.startswith("169.254.")
        ):
            try:
                ipaddress.ip_address(ip)
            except ValueError:
                return
            ips.append(ip)

    # 1) psutil, when available: enumerates every interface
    try:
        import psutil  # type: ignore

        for addrs in psutil.net_if_addrs().values():
            for a in addrs:
                if getattr(a, "family", None) == socket.AF_INET:
                    _add(a.address)
    except Exception:  # noqa: BLE001 - psutil optional
        pass

    # 2) platform commands (ipconfig / ip addr / hostname -I)
    try:
        import re
        import subprocess

        if sys.platform.startswith("win"):
            out = subprocess.run(
                ["ipconfig"], capture_output=True, text=True, encoding="gbk",
                errors="ignore", timeout=10,
            ).stdout
        else:
            out = ""
            for cmd in (["hostname", "-I"], ["ip", "-4", "-o", "addr"]):
                try:
                    out += subprocess.run(
                        cmd, capture_output=True, text=True, errors="ignore", timeout=10
                    ).stdout
                except Exception:  # noqa: BLE001
                    continue
        for m in re.findall(r"\b(\d{1,3}(?:\.\d{1,3}){3})\b", out or ""):
            if m.startswith("127.") or m.startswith("169.254."):
                continue
            _add(m)
    except Exception:  # noqa: BLE001 - command probing is best-effort
        pass

    # 3) hostname resolution + default-route trick
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            _add(info[4][0])
    except OSError:
        pass
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.connect(("8.8.8.8", 53))
            _add(sock.getsockname()[0])
        finally:
            sock.close()
    except OSError:
        pass
    return ips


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


def _has_reachable_ip(names: list[str]) -> bool:
    for n in names:
        try:
            ip = ipaddress.ip_address(n)
        except ValueError:
            continue  # DNS names are fine; loopback handled below
        if not ip.is_loopback and str(ip) not in _UNUSABLE_IPS:
            return True
    return False


def inspect_cert(path: str) -> int:
    """Print SAN + validity of an existing certificate (troubleshooting aid)."""
    from cryptography import x509

    cert = x509.load_pem_x509_certificate(Path(path).read_bytes())
    print(f"[cert] subject: {cert.subject.rfc4514_string()}")
    print(f"[cert] valid until: {cert.not_valid_after_utc.isoformat()}")
    try:
        san = cert.extensions.get_extension_for_class(x509.SubjectAlternativeName)
        dns = san.value.get_values_for_type(x509.DNSName)
        ips = san.value.get_values_for_type(x509.IPAddress)
        print(f"[cert] DNS SAN: {dns}")
        print(f"[cert] IP SAN:  {[str(i) for i in ips]}")
        print(
            "[cert] tip: the headset must access the gateway by one of the SAN "
            "addresses above; IPs not listed cause certificate warnings/blank pages."
        )
    except x509.ExtensionNotFound:
        print("[cert] warning: certificate has no SAN extension; modern browsers will reject it")
    return 0


def generate(
    ips: list[str],
    *,
    dns: list[str] | None = None,
    days: int = 365,
    out_dir: str = ".",
    common_name: str = "teleop-gateway",
    auto_fallback: bool = True,
) -> tuple[Path, Path]:
    from cryptography import x509
    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import rsa
    from cryptography.x509.oid import NameOID

    san_names = _san_names(ips, dns or [])
    if auto_fallback and not _has_reachable_ip(san_names):
        extra = local_ipv4_addresses()
        if extra:
            print(
                "[cert] note: no reachable LAN IP in the SAN — automatically added this "
                f"host's addresses: {extra} (use --ip/--all-local-ips to control this)."
            )
            san_names = _san_names(ips + extra, dns or [])
        else:
            print(
                "[cert] warning: could not determine a reachable LAN IP; the certificate "
                "only covers localhost — IP-based access will fail. Consider "
                "adb reverse + http://localhost or pass --ip <LAN IP>.",
                file=sys.stderr,
            )

    key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    subject = issuer = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, common_name)])
    san_entries: list[x509.GeneralName] = []
    for n in san_names:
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
    parser.add_argument("--inspect", default=None, metavar="CERT",
                        help="print SAN/validity of an existing certificate and exit")
    args = parser.parse_args(argv)
    if args.inspect:
        return inspect_cert(args.inspect)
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
        "[cert] headsets must trust (or click through) this certificate; the headset "
        "must access the gateway by an address listed in the SAN (check with --inspect)."
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
