#!/usr/bin/env python3
"""List every VISA resource with its *IDN? reply.

Run this to find the oscilloscope's exact resource string, then paste it
into config.SCOPE_RESOURCE.  Run it with ALL USB devices connected so you
can see what auto-find would otherwise pick up.

    python list_instruments.py
"""

import pyvisa

SCOPE_RESOURCE = "USB0::0x5345::0x1234::SN12345678::INSTR"   # <- yours


def main():
    rm = pyvisa.ResourceManager()
    resources = rm.list_resources()

    if not resources:
        print("\n  No VISA resources found.")
        print("  Check the USB cable, the VISA backend, and that no other")
        print("  application holds the instrument.\n")
        return

    print(f"\n  {len(resources)} VISA resource(s):\n")
    for r in resources:
        print(f"  {r}")
        try:
            dev = rm.open_resource(r)
            dev.timeout = 2000
            idn = dev.query("*IDN?").strip()
            print(f"      -> {idn}")
            if "720681" in idn or "MULTICOMP" in idn.upper():
                print("      ** THIS IS THE SCOPE -- copy the line above **")
            dev.close()
        except Exception as e:
            print(f"      -> could not query: {e}")
        print()


if __name__ == "__main__":
    main()
