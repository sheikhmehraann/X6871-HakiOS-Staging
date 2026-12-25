#!/usr/bin/env python3
import struct
import sys

NAMES = [
    ("stub_slot", "_loader_stub_slot"),
    ("vc_colors", "_vc_colors"),
    ("log", "_loader_log"),
    ("log_len", "_loader_log_len"),
    ("log_ring_at", "_loader_log_ring_at"),
    ("log_wrapped", "_loader_log_wrapped"),
    ("panic_str", "_debugger_panic_str"),
    ("panic_args", "_debugger_panic_args"),
    ("iso_font", "_iso_font"),
    ("msgbufp", "_msgbufp"),
    ("cpu_ttep", "_cpu_ttep"),
    ("live", "_loader_live"),
    ("uart_tx_ready", "_vmapple_uart_transmit_ready"),
    ("uart_tx_data", "_vmapple_uart_transmit_data"),
    ("uart_rx_ready", "_vmapple_uart_receive_ready"),
    ("uart_putc", "_uart_putc"),
    ("uart_putc_options", "_uart_putc_options"),
    ("log_putc", "_loader_log_putc"),
    ("nprocs", "_nprocs"),
    ("tasks_count", "_tasks_count"),
    ("initproc", "_initproc"),
    ("gic_cpu_init", "_gic_v3_irq_cpu_init"),
    ("gic_unhandled_count", "_gic_unhandled_count"),
    ("gic_last_unhandled", "_gic_last_unhandled"),
    ("gic_active_iar", "_gic_active_iar"),
    ("host_keep", "_hakios_host_keep"),
    ("host_keep_len", "_hakios_host_keep_len"),
    ("host_keep_dropped", "_hakios_host_keep_dropped"),
]


def main():
    kernel_path, out_path = sys.argv[1], sys.argv[2]
    k = open(kernel_path, "rb").read()
    _, _, _, _, ncmds, _, _, _ = struct.unpack_from("<8I", k, 0)
    off = 32
    symoff = nsyms = stroff = strsize = 0
    for _ in range(ncmds):
        cmd, sz = struct.unpack_from("<2I", k, off)
        if cmd == 0x2:
            symoff, nsyms, stroff, strsize = struct.unpack_from("<4I", k, off + 8)
            break
        off += sz
    if not nsyms:
        raise SystemExit("LC_SYMTAB not found")
    want = {sym: field for field, sym in NAMES}
    found = {}
    strtab = k[stroff:stroff + strsize]
    for i in range(nsyms):
        strx, _, _, _, n_value = struct.unpack_from("<IBBHQ", k, symoff + i * 16)
        if strx < strsize:
            end = strtab.find(b"\x00", strx)
            name = strtab[strx:end].decode("ascii", "ignore")
            if name in want and n_value:
                found[want[name]] = n_value
    with open(out_path, "w") as fp:
        fp.write("#ifndef XNU_SYMS_X6871_H\n#define XNU_SYMS_X6871_H\nstatic inline void fill_presolved_syms(struct xnu_syms *s) {\n")
        for field, _ in NAMES:
            val = found.get(field, 0)
            fp.write(f"\ts->{field} = 0x{val:x}ULL;\n")
        fp.write("}\n#endif\n")
    print(f"Resolved {len(found)}/{len(NAMES)} symbols -> {out_path}")


if __name__ == "__main__":
    main()
