#!/usr/bin/env python3
"""Generate the Rev1 board's pin constraints from the layout netlist table.

fpga/boards/hdemg_rev1_netlist_pins.csv is the table exported from the Altium
netlist (net, ball, Xilinx pin name, bank, voltage, I/O standard). It is the
only place a ball number is typed by a person. This script renames each net
to its HDL port and writes:

    fpga/boards/hdemg_rev1_pins.xdc     pins, I/O standards, pulls, config
    fpga/boards/hdemg_rev1_pinmap.csv   net -> port -> ball, with the pin
                                        function and bank the netlist claims,
                                        which fpga/vivado/pincheck_rev1.tcl
                                        compares with Vivado's package data

A new netlist export replaces the input CSV; rerun this and the pin check.

fpga/boards/hdemg_rev1_netlist_additions.csv (optional, same columns) holds
pins read from a newer schematic than the netlist export. Each row is merged
into its group. When a later export carries the same net on the same ball the
row is ignored (and should then be deleted); a different ball is an error.

Usage:
    python3 tools/gen_rev1_pins.py            # write the generated files
    python3 tools/gen_rev1_pins.py --check    # exit 1 if they are stale
"""
import argparse
import csv
import io
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = ROOT / "fpga/boards/hdemg_rev1_netlist_pins.csv"
ADD = ROOT / "fpga/boards/hdemg_rev1_netlist_additions.csv"
XDC = ROOT / "fpga/boards/hdemg_rev1_pins.xdc"
MAP = ROOT / "fpga/boards/hdemg_rev1_pinmap.csv"

# Nets with a one-off name. Everything else follows a pattern (below).
FIXED = {
    "CLK_100M": "clk_100m",
    "RST_BTN": "rst_btn",
    "ESP_READY_SDIO_CLK": "esp_ready",
    "FPGA_QSPI_CLK": "qspi_sclk",
    "FPGA_QSPI_CS_SDIO_CMD": "qspi_cs_n",
    "FPGA_QSPI_D0_SDIO_D0": "qspi_dq[0]",
    "IMU_CS": "imu_cs_n",
    "IMU_INT1": "imu_int1",
    "IMU_MISO": "imu_miso",
    "IMU_SYNC": "imu_sync",
    "MAG_CS": "mag_cs_n",
    "MAG_INT": "mag_int",
    "MAG_MISO": "mag_miso",
    "SENS_MOSI": "sens_mosi",
    "SENS_SCLK": "sens_sclk",
    "BUF_CLK": "buf_clk",
    "BUF_CS": "buf_cs_n[0]",
    "BUF_CS2": "buf_cs_n[1]",
    "FPGA_UART_RX": "uart_rx",
    "FPGA_UART_TX": "uart_tx",
    "SD_CD": "sd_cd_n",
    "SD_CLK": "sd_clk",
    "SD_CMD": "sd_cmd",
}

PATTERNS = [
    # AFE ports A..D are index 0..3. CS is active low, so its pair is csn_p/csn_n.
    (r"(CS|SCLK|MOSI|MISO1|MISO2)_([ABCD])_([PN])",
     lambda m: "afe_%s_%s[%d]" % ("csn" if m[1] == "CS" else m[1].lower(),
                                  m[3].lower(), "ABCD".index(m[2]))),
    (r"CONN_SEL_([ABCD])", lambda m: "conn_sel[%d]" % "ABCD".index(m[1])),
    (r"FPGA_QSPI_D([123])", lambda m: "qspi_dq[%s]" % m[1]),
    (r"SDIO_D([123])", lambda m: "sdio_d[%s]" % m[1]),
    (r"GPIO_(\d\d)", lambda m: "gpio[%d]" % int(m[1])),
    (r"FPGA_LED([012])", lambda m: "led[%s]" % m[1]),
    (r"BUF_IO([0-3])", lambda m: "buf_io[%s]" % m[1]),
    (r"SD_DAT([0-3])", lambda m: "sd_dat[%s]" % m[1]),
]

# Groups that are not user I/O: the configuration logic owns these pins.
NOT_PORTS = {"Config / JTAG", "Config flash"}

# Per-port properties the netlist table cannot know.
EXTRA = [
    # Internal 100 ohm termination on every LVDS input pair.
    (r"afe_miso[12]_[pn]\[\d\]", "DIFF_TERM TRUE"),
    # The board has no resistor on this net. Pulled down, an ESP32 that is
    # unpowered, in reset or booting reads as "not ready".
    (r"esp_ready", "PULLDOWN TRUE"),
    # Both sensor interrupt lines float, or sit at the wrong level, until the
    # sensor has been set up.
    (r"imu_int1|mag_int", "PULLDOWN TRUE"),
    # The board pulls up only IO2 and IO3. With these, a missing PSRAM chip
    # answers its identity read with all ones instead of noise.
    (r"buf_io\[[01]\]", "PULLUP TRUE"),
]


def port_for(net):
    if net in FIXED:
        return FIXED[net]
    for pat, fn in PATTERNS:
        m = re.fullmatch(pat, net)
        if m:
            return fn(m)
    raise SystemExit("no HDL port name for net %r: add it to gen_rev1_pins.py" % net)


def read_table(path):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            net = r["Signal (net)"]
            is_port = r["Group"] not in NOT_PORTS
            rows.append({
                "group": r["Group"],
                "net": net,
                "port": port_for(net) if is_port else "",
                "ball": r["Ball"],
                "pin_func": r["Xilinx pin name"],
                "bank": r["Bank"],
                "iostandard": r["I/O standard"] if is_port else "",
                "note": r["Note"],
            })
    return rows


def load():
    rows = read_table(SRC)
    if ADD.exists():
        by_net = {r["net"]: r for r in rows}
        for a in read_table(ADD):
            have = by_net.get(a["net"])
            if have:
                if have["ball"] != a["ball"]:
                    raise SystemExit("net %s: the netlist says ball %s, the additions "
                                     "file says %s" % (a["net"], have["ball"], a["ball"]))
                print("note: %s is now in the netlist export; delete it from %s"
                      % (a["net"], ADD.name))
                continue
            # Keep the row with its group so the XDC stays grouped.
            last = max((i for i, r in enumerate(rows) if r["group"] == a["group"]),
                       default=len(rows) - 1)
            rows.insert(last + 1, a)
            by_net[a["net"]] = a
    seen_ball, seen_port = {}, {}
    for r in rows:
        if r["ball"] in seen_ball:
            raise SystemExit("ball %s is on two nets: %s and %s"
                             % (r["ball"], seen_ball[r["ball"]], r["net"]))
        seen_ball[r["ball"]] = r["net"]
        if r["port"]:
            if r["port"] in seen_port:
                raise SystemExit("port %s comes from two nets" % r["port"])
            seen_port[r["port"]] = r["net"]
    return rows


def render_xdc(rows):
    out = []
    w = out.append
    w("## hdemg_rev1_pins.xdc -- HD-EMG Rev1 board, XC7S50 in CSGA324, speed -2.")
    w("## GENERATED by tools/gen_rev1_pins.py from hdemg_rev1_netlist_pins.csv")
    w("## and hdemg_rev1_netlist_additions.csv.")
    w("## Do not edit: change the netlist table or the script, then regenerate.")
    w("##")
    w("## Bank 34 = 2.5 V (LVDS_25). Banks 14, 15, 16, 35 = 3.3 V (LVCMOS33).")
    w("## Physical constraints and the board clock only. Timing exceptions")
    w("## belong to the design that needs them, not to the board.")
    w("")
    w("## Configuration: master SPI x4 from the S25FL128L, 3.3 V bank 14.")
    w("## CONFIG_MODE makes Vivado reserve the flash pins, so a user signal")
    w("## placed on one of them is reported.")
    w("set_property CFGBVS VCCO                      [current_design]")
    w("set_property CONFIG_VOLTAGE 3.3               [current_design]")
    w("set_property CONFIG_MODE SPIx4                [current_design]")
    w("set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4  [current_design]")
    w("set_property BITSTREAM.GENERAL.COMPRESS TRUE  [current_design]")
    group = None
    for r in rows:
        if r["group"] != group:
            group = r["group"]
            w("")
            w("## " + group)
        if not r["port"]:
            w("## %-10s %-4s %s (configuration pin, not a port)"
              % (r["net"], r["ball"], r["pin_func"]))
            continue
        props = "PACKAGE_PIN %-3s IOSTANDARD %s" % (r["ball"], r["iostandard"])
        for pat, extra in EXTRA:
            if re.fullmatch(pat, r["port"]):
                props += " " + extra
        line = "set_property -dict {%s} [get_ports {%s}]" % (props, r["port"])
        comment = r["net"] + (", " + r["note"] if r["note"] else "")
        w("%-88s ;# %s" % (line, comment))
    w("")
    w("## 100 MHz oscillator")
    w("create_clock -name clk_100m -period 10.000 [get_ports clk_100m]")
    w("")
    return "\n".join(out)


def render_map(rows):
    buf = io.StringIO()
    wr = csv.writer(buf, lineterminator="\n")
    wr.writerow(["net", "port", "ball", "pin_func", "bank", "iostandard"])
    for r in rows:
        wr.writerow([r["net"], r["port"], r["ball"], r["pin_func"], r["bank"],
                     r["iostandard"]])
    return buf.getvalue()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true",
                    help="exit 1 if the generated files are stale")
    args = ap.parse_args()

    rows = load()
    stale = False
    for path, text in ((XDC, render_xdc(rows)), (MAP, render_map(rows))):
        if args.check:
            if not path.exists() or path.read_text() != text:
                print("STALE: %s" % path.relative_to(ROOT))
                stale = True
        else:
            path.write_text(text)
            print("wrote %s" % path.relative_to(ROOT))
    ports = sum(1 for r in rows if r["port"])
    print("%d nets: %d user ports, %d configuration pins"
          % (len(rows), ports, len(rows) - ports))
    if stale:
        sys.exit(1)


if __name__ == "__main__":
    main()
