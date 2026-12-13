"""USB transport for the DUML pipe: MI4, bulk OUT 0x04 / IN 0x85.

pyusb is imported lazily so the frame layer and the unit tests work on any
python without pyusb installed. Every read is bounded: one
``dev.read(EP_IN, 512, timeout_ms)`` call — no retry loops here; the client
decides how long to keep polling within its own deadline.
"""

from __future__ import annotations

import sys

VID_DJI = 0x2CA3
PID_GOGGLES_N3 = 0x0020

IFACE_DUML = 0x04
EP_OUT_DUML = 0x04
EP_IN_DUML = 0x85
READ_SIZE = 512  # MI4 bulk IN max packet size is 512 (USB 2.0 high-speed)


class TransportError(RuntimeError):
    pass


class UsbTransport:
    """Owns the pyusb device handle and the MI4 interface claim."""

    def __init__(
        self,
        dev,
        iface: int = IFACE_DUML,
        ep_out: int = EP_OUT_DUML,
        ep_in: int = EP_IN_DUML,
        on_wire=None,
    ) -> None:
        self.dev = dev
        self.iface = iface
        self.ep_out = ep_out
        self.ep_in = ep_in
        self._claimed = False
        self.on_wire = on_wire  # optional callable(direction: str, data: bytes)

    def _emit(self, direction: str, data: bytes) -> None:
        if self.on_wire is not None:
            try:
                self.on_wire(direction, data)
            except Exception:
                pass

    # -- discovery ---------------------------------------------------------

    @classmethod
    def find(
        cls,
        vid: int = VID_DJI,
        pid: int = PID_GOGGLES_N3,
        iface: int = IFACE_DUML,
        ep_out: int = EP_OUT_DUML,
        ep_in: int = EP_IN_DUML,
        on_wire=None,
    ) -> "UsbTransport":
        """Find the goggles and claim the DUML interface, or raise.

        Raises TransportError with an actionable message when the device is
        absent or the interface cannot be claimed (permissions/udev).
        """
        try:
            import usb.core
            import usb.util
        except ImportError as exc:  # pragma: no cover - environment issue
            raise TransportError(
                "pyusb is not installed in this python; install with: "
                "pip install pyusb"
            ) from exc

        devs = list(usb.core.find(find_all=True, idVendor=vid, idProduct=pid) or [])
        if not devs:
            raise TransportError(
                f"no goggles {vid:04x}:{pid:04x} on USB — connect in PC/OTG "
                "mode (Settings > About > OTG Wired Connection) and retry"
            )

        # Validate the DUML interface exists in the active configuration.
        # On Windows (libusb-win32), each composite interface appears as a separate handle.
        dev = None
        intf = None
        seen_ifaces: list[int] = []
        last_cfg_err: Exception | None = None
        for candidate in devs:
            try:
                cfg = candidate.get_active_configuration()
            except usb.core.USBError as exc:
                last_cfg_err = exc
                continue
            for i in cfg:
                seen_ifaces.append(i.bInterfaceNumber)
                if i.bInterfaceNumber == iface:
                    endpoints = {ep.bEndpointAddress for ep in i}
                    if ep_out in endpoints and ep_in in endpoints:
                        dev = candidate
                        intf = i
                        break
            if dev is not None:
                break

        if dev is None or intf is None:
            if not seen_ifaces and last_cfg_err is not None:
                raise TransportError(f"cannot read active configuration: {last_cfg_err}") from last_cfg_err
            raise TransportError(
                f"interface {iface} (MI{iface}) with endpoints 0x{ep_out:02x}/0x{ep_in:02x} "
                f"not found; exposed interfaces: "
                + ", ".join(str(n) for n in sorted(set(seen_ifaces)))
            )

        try:
            if dev.is_kernel_driver_active(intf.bInterfaceNumber):
                dev.detach_kernel_driver(intf.bInterfaceNumber)
        except (NotImplementedError, usb.core.USBError):
            pass  # no kernel driver bound — fine
        try:
            usb.util.claim_interface(dev, intf.bInterfaceNumber)
        except usb.core.USBError as exc:
            raise TransportError(
                f"cannot claim MI{iface} ({exc}); check udev rules "
                "(50-dji-rea.rules / 99-dji.rules) and group membership"
            ) from exc

        t = cls(dev, iface=intf.bInterfaceNumber, ep_out=ep_out, ep_in=ep_in,
                on_wire=on_wire)
        t._claimed = True
        return t

    # -- io ----------------------------------------------------------------

    def write(self, data: bytes, timeout_ms: int = 1000) -> int:
        """Write raw bytes to the bulk OUT endpoint; returns bytes written."""
        self._emit("TX", data)
        try:
            return self.dev.write(self.ep_out, data, timeout_ms)
        except Exception as exc:
            raise TransportError(f"bulk OUT 0x{self.ep_out:02x}: {exc}") from exc

    def read(self, timeout_ms: int = 100) -> bytes:
        """One bounded read from the bulk IN endpoint (<= READ_SIZE bytes).

        A timeout returns b"" — never raises for an empty endpoint, never
        loops.
        """
        try:
            data = bytes(self.dev.read(self.ep_in, READ_SIZE, timeout_ms))
        except Exception as exc:
            # pyusb signals USB timeout as USBError with errno ETIMEDOUT;
            # any other error (disconnect, stall, no device) is fatal.
            if getattr(exc, "errno", None) == 110 or "timed out" in str(exc).lower() or "timeout" in str(exc).lower():
                return b""
            raise TransportError(f"bulk IN 0x{self.ep_in:02x}: {exc}") from exc
        if data:
            self._emit("RX", data)
        return data

    def close(self) -> None:
        if self._claimed:
            try:
                import usb.util

                usb.util.dispose_resources(self.dev)
            except Exception:
                pass
            self._claimed = False

    def __enter__(self) -> "UsbTransport":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


def describe(transport: UsbTransport) -> str:
    """One-line device description for logs."""
    d = transport.dev
    try:
        product = f" {d.product}"
    except Exception:
        product = ""
    return f"{d.idVendor:04x}:{d.idProduct:04x} bus {d.bus} addr {d.address}{product}"


def _pyusb_hint() -> str:  # pragma: no cover - cosmetic helper
    return sys.executable
