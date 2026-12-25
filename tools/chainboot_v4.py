#!/usr/bin/env python3
import gzip
import lz4.block
import struct
import sys

BOOT_PARTITION = 64 * 1024 * 1024
CHAIN_OFFSET = 0x40000
LZ4_LEGACY_MAGIC = 0x184C2102
LZ4_BLOCK_MAX = 8 * 1024 * 1024


def pad(data, align):
    rem = len(data) % align
    return data if rem == 0 else data + b"\0" * (align - rem)


def unpack_v4(raw):
    if raw[:8] != b"ANDROID!":
        raise SystemExit("not an Android boot image")
    ksize = struct.unpack_from("<I", raw, 8)[0]
    rsize = struct.unpack_from("<I", raw, 20)[0]
    hdr_ver = struct.unpack_from("<I", raw, 40)[0]
    if hdr_ver != 4:
        raise SystemExit(f"expected boot header v4, got v{hdr_ver}")
    page = 4096
    k_off = page
    r_off = k_off + len(pad(raw[k_off:k_off + ksize], page))
    header = raw[:page]
    kernel_raw = raw[k_off:k_off + ksize]
    ramdisk = raw[r_off:r_off + rsize] if rsize else b""
    avb_idx = raw.rfind(b"AVBf")
    footer = raw[avb_idx:] if avb_idx > 0 else b""
    return page, header, kernel_raw, ramdisk, footer


def decompress_kernel(kraw):
    if kraw[:2] == b"\x1f\x8b":
        return gzip.decompress(kraw)
    if struct.unpack_from("<I", kraw, 0)[0] != LZ4_LEGACY_MAGIC:
        raise SystemExit("unsupported kernel compression")
    out = bytearray()
    pos = 4
    while pos + 4 <= len(kraw):
        bsz = struct.unpack_from("<I", kraw, pos)[0]
        pos += 4
        if bsz == 0 or pos + bsz > len(kraw):
            break
        out.extend(lz4.block.decompress(kraw[pos:pos + bsz], uncompressed_size=LZ4_BLOCK_MAX))
        pos += bsz
    return bytes(out)


def compress_lz4_legacy(data):
    out = bytearray(struct.pack("<I", LZ4_LEGACY_MAGIC))
    for i in range(0, len(data), LZ4_BLOCK_MAX):
        chunk = data[i:i + LZ4_BLOCK_MAX]
        comp = lz4.block.compress(chunk, mode="default", store_size=False)
        out.extend(struct.pack("<I", len(comp)))
        out.extend(comp)
    return bytes(out)


def main():
    args = sys.argv[1:]
    use_gzip = False
    no_android = False
    if "--gzip" in args:
        use_gzip = True
        args.remove("--gzip")
    if "--no-android" in args:
        no_android = True
        args.remove("--no-android")
    if len(args) < 3:
        raise SystemExit("usage: chainboot_v4.py [--gzip] [--no-android] <stock-boot.img> <loader.bin> <out.img> [payload.bin]")

    src, prog_path, out_path = args[:3]
    payload = open(args[3], "rb").read() if len(args) > 3 else b""
    raw = open(src, "rb").read()

    page, header, kernel_raw, ramdisk, footer = unpack_v4(raw)
    was_lz4 = struct.unpack_from("<I", kernel_raw, 0)[0] == LZ4_LEGACY_MAGIC
    image = b"" if no_android else decompress_kernel(kernel_raw)
    if not no_android and image[0x38:0x3C] != b"ARM\x64":
        raise SystemExit("decompressed Android kernel is not an arm64 Image")
    linux_image_size = 0 if no_android else struct.unpack_from("<Q", image, 0x10)[0]

    prog = bytearray(open(prog_path, "rb").read())
    if prog[0x38:0x3C] != b"ARM\x64":
        raise SystemExit("loader binary has no arm64 Image header")
    if len(prog) > CHAIN_OFFSET:
        raise SystemExit(f"loader {len(prog)} bytes exceeds CHAIN_OFFSET {CHAIN_OFFSET}")

    payload_off = CHAIN_OFFSET + len(pad(image, 16)) if payload else 0
    total = max(CHAIN_OFFSET + linux_image_size, payload_off + len(payload))
    struct.pack_into("<Q", prog, 0x10, (total + 0xFFFFF) & ~0xFFFFF)
    struct.pack_into("<Q", prog, 0x28, len(image))
    struct.pack_into("<Q", prog, 0x30, payload_off)

    blob = bytes(prog) + b"\0" * (CHAIN_OFFSET - len(prog)) + image
    if payload:
        blob = pad(blob, 16) + payload

    if not use_gzip and was_lz4:
        new_kernel = compress_lz4_legacy(blob)
        fmt = "lz4"
    else:
        new_kernel = gzip.compress(blob, 9, mtime=0)
        fmt = "gz"

    hdr = bytearray(header)
    struct.pack_into("<I", hdr, 8, len(new_kernel))
    body = bytes(hdr) + pad(new_kernel, page) + (pad(ramdisk, page) if ramdisk else b"")
    if len(body) + len(footer) > BOOT_PARTITION:
        raise SystemExit(f"output {len(body) + len(footer)} exceeds {BOOT_PARTITION} bytes")

    img = body + b"\0" * (BOOT_PARTITION - len(body) - len(footer)) + footer
    open(out_path, "wb").write(img)
    print(f"{out_path}: {len(img)} bytes (loader {len(prog)}, Image {len(image)}, payload {len(payload)}, {fmt} {len(new_kernel)})")


if __name__ == "__main__":
    main()
