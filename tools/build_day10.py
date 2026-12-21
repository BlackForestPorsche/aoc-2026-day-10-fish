#!/usr/bin/env python3
"""Generate day10.fish.

This script only lays out rows, literals, and portals. The generated ><>
program reads the maps, searches, and prints both products.
"""

from pathlib import Path

# fish.py stores puts as codebox[row][column] and addresses them as column row.
BUF = -2
GRID = -3
GX = -4
GY = -5
NEI = -6  # direction d uses row NEI-d
VIS = -10
VGEN = -11
QX = -12
QD = -13
RX = -14
HASH = -20
HGEN = -21
QDEP = -22
CUR = -23
NXT = -24
# queue robot positions: robot r uses row QPOS-r
QPOS = -40

NAMES = """
INLEN INPOS CH WIDTH HEIGHT NROB P1 P2 R1 R2
QH QT CD IDX CELLS RI RJ KEY PROBE HSIZE
GEN X Y DX DY DIRI NX NY STEPS ALLS
TMP NCOMP SAW REGLEN TX TY OCC MODE POS NP
""".split()
S = {name: i for i, name in enumerate(NAMES)}


def lit(n: int) -> str:
    n = int(n)
    if n < 0:
        return "0" + lit(-n) + "-"
    if n < 16:
        return format(n, "x")
    out = []
    for i, ch in enumerate(str(n)):
        d = format(int(ch), "x")
        out.append(d if i == 0 else "a*" + d + "+")
    return "".join(out)


class Asm:
    PORTAL = 16

    def __init__(self):
        self.rows = []
        self.labels = {}

    def label(self, name):
        if name in self.labels:
            raise RuntimeError("duplicate " + name)
        self.labels[name] = len(self.rows)
        self.rows.append(">")

    def emit(self, code):
        self.rows[-1] += code

    def jump(self, name):
        self.rows[-1] += "\x1e" + name + "\x1e"

    def branch(self, if_nonzero, if_zero):
        prefix = self._len(self.rows[-1])
        self.rows[-1] += "?v"
        self.jump(if_zero)
        self.rows.append(" " * (prefix + 1) + ">")
        self.jump(if_nonzero)

    def _len(self, row):
        n = 0
        i = 0
        while i < len(row):
            if row[i] == "\x1e":
                j = row.index("\x1e", i + 1)
                n += self.PORTAL
                i = j + 1
            else:
                n += 1
                i += 1
        return n

    def render(self):
        lines = []
        for row in self.rows:
            out = []
            i = 0
            while i < len(row):
                if row[i] == "\x1e":
                    j = row.index("\x1e", i + 1)
                    name = row[i + 1 : j]
                    if name not in self.labels:
                        raise RuntimeError("missing " + name)
                    portal = ">" + lit(0) + lit(self.labels[name]) + "."
                    if len(portal) > self.PORTAL:
                        raise RuntimeError("portal too wide " + portal)
                    out.append(portal + " " * (self.PORTAL - len(portal)))
                    i = j + 1
                else:
                    out.append(row[i])
                    i += 1
            lines.append("".join(out).rstrip())
        return "\n".join(lines) + "\n"


def g(slot):
    return lit(S[slot]) + "01-g"


def pset(slot):
    return lit(S[slot]) + "01-p"


def build():
    a = Asm()

    def L(name):
        a.label(name)

    def E(code):
        a.emit(code)

    def J(name):
        a.jump(name)

    def B(nz, z):
        a.branch(nz, z)

    def seti(slot, value):
        E(lit(value) + pset(slot))

    L("start")
    seti("P1", 1)
    seti("P2", 1)
    seti("INLEN", 0)
    seti("HSIZE", 262144)
    seti("GEN", 1)
    J("read")

    L("read")
    E("i" + pset("CH"))
    E(g("CH") + "0(")
    B("read_done", "read_store")

    L("read_store")
    E(g("CH") + g("INLEN") + lit(BUF) + "p")
    E(g("INLEN") + "1+" + pset("INLEN"))
    J("read")

    L("read_done")
    seti("INPOS", 0)
    J("region")

    L("region")
    seti("REGLEN", 0)
    seti("SAW", 0)
    seti("WIDTH", 0)
    seti("HEIGHT", 0)
    seti("NROB", 0)
    seti("X", 0)
    J("scan")

    L("scan")
    E(g("INPOS") + g("INLEN") + "=")
    B("scan_eof", "scan_take")

    L("scan_take")
    E(g("INPOS") + lit(BUF) + "g" + pset("CH"))
    E(g("INPOS") + "1+" + pset("INPOS"))
    E(g("CH") + lit(13) + "=")
    B("scan", "scan_cr")

    L("scan_cr")
    E(g("CH") + lit(10) + "=")
    B("scan_nl", "scan_char")

    L("scan_char")
    # First pass only measures. Cells are stored after WIDTH is known.
    E(g("SAW") + "0=")
    B("scan_new_row", "scan_char_go")

    L("scan_new_row")
    seti("SAW", 1)
    E(g("HEIGHT") + "1+" + pset("HEIGHT"))
    seti("X", 0)
    J("scan_char_go")

    L("scan_char_go")
    E(g("HEIGHT") + "1=")
    B("scan_width", "scan_width_done")

    L("scan_width")
    E(g("X") + "1+" + pset("WIDTH"))
    J("scan_width_done")

    L("scan_width_done")
    # Store character at REGLEN for the fill pass.
    E(g("CH") + g("REGLEN") + lit(GRID) + "p")
    E(g("REGLEN") + "1+" + pset("REGLEN"))
    E(g("X") + "1+" + pset("X"))
    J("scan")

    L("scan_nl")
    E(g("SAW") + "0=")
    B("scan_blank", "scan_nl_end")

    L("scan_nl_end")
    seti("SAW", 0)
    J("scan")

    L("scan_blank")
    E(g("HEIGHT") + "0=")
    B("scan", "region_ready")

    L("scan_eof")
    E(g("HEIGHT") + "0=")
    B("done", "region_ready")

    L("region_ready")
    E(g("WIDTH") + g("HEIGHT") + "*" + pset("CELLS"))
    seti("IDX", 0)
    seti("RI", 0)
    seti("X", 0)
    seti("Y", 0)
    J("fill")

    L("fill")
    E(g("IDX") + g("CELLS") + "=")
    B("neighbors", "fill_cell")

    L("fill_cell")
    E(g("IDX") + lit(GRID) + "g" + pset("CH"))
    E(g("X") + g("IDX") + lit(GX) + "p")
    E(g("Y") + g("IDX") + lit(GY) + "p")
    E(g("CH") + lit(ord("#")) + "=")
    B("fill_wall", "fill_open")

    L("fill_wall")
    E("0" + g("IDX") + lit(GRID) + "p")
    J("fill_step")

    L("fill_open")
    E(g("CH") + lit(ord("S")) + "=")
    B("fill_shelter", "fill_path")

    L("fill_shelter")
    E("2" + g("IDX") + lit(GRID) + "p")
    J("fill_robot")

    L("fill_path")
    E("1" + g("IDX") + lit(GRID) + "p")
    J("fill_robot")

    L("fill_robot")
    E(g("CH") + lit(ord("@")) + "=")
    B("fill_robot_yes", "fill_step")

    L("fill_robot_yes")
    E(g("IDX") + g("NROB") + lit(RX) + "p")
    E(g("NROB") + "1+" + pset("NROB"))
    J("fill_step")

    L("fill_step")
    E(g("IDX") + "1+" + pset("IDX"))
    E(g("X") + "1+" + pset("X"))
    E(g("X") + g("WIDTH") + "=")
    B("fill_next_row", "fill")

    L("fill_next_row")
    seti("X", 0)
    E(g("Y") + "1+" + pset("Y"))
    J("fill")

    # Neighbor table: -1 means blocked.
    L("neighbors")
    seti("IDX", 0)
    J("nei_cell")

    L("nei_cell")
    E(g("IDX") + g("CELLS") + "=")
    B("part1", "nei_dirs")

    L("nei_dirs")
    seti("DIRI", 0)
    J("nei_dir")

    L("nei_dir")
    E(g("DIRI") + "4=")
    B("nei_next", "nei_setup")

    L("nei_setup")
    seti("DX", 0)
    seti("DY", 0)
    E(g("DIRI") + "0=")
    B("nei_right", "nei_n0")
    L("nei_n0")
    E(g("DIRI") + "1=")
    B("nei_left", "nei_n1")
    L("nei_n1")
    E(g("DIRI") + "2=")
    B("nei_down", "nei_up")
    L("nei_right")
    seti("DX", 1)
    J("nei_apply")
    L("nei_left")
    seti("DX", -1)
    J("nei_apply")
    L("nei_down")
    seti("DY", 1)
    J("nei_apply")
    L("nei_up")
    seti("DY", -1)
    J("nei_apply")

    L("nei_apply")
    E(g("IDX") + lit(GRID) + "g0=")
    B("nei_block", "nei_from_open")

    L("nei_from_open")
    E(g("IDX") + lit(GX) + "g" + g("DX") + "+" + pset("NX"))
    E(g("IDX") + lit(GY) + "g" + g("DY") + "+" + pset("NY"))
    E(g("NX") + "0(")
    B("nei_block", "nei_x")
    L("nei_x")
    E(g("NX") + g("WIDTH") + "(")
    B("nei_y0", "nei_block")
    L("nei_y0")
    E(g("NY") + "0(")
    B("nei_block", "nei_y")
    L("nei_y")
    E(g("NY") + g("HEIGHT") + "(")
    B("nei_dest", "nei_block")
    L("nei_dest")
    E(g("NY") + g("WIDTH") + "*" + g("NX") + "+" + pset("TMP"))
    E(g("TMP") + lit(GRID) + "g0=")
    B("nei_block", "nei_ok")
    L("nei_ok")
    E(g("TMP") + g("IDX") + lit(NEI) + g("DIRI") + "-" + "p")
    J("nei_dir_inc")
    L("nei_block")
    E("01-" + g("IDX") + lit(NEI) + g("DIRI") + "-" + "p")
    J("nei_dir_inc")
    L("nei_dir_inc")
    E(g("DIRI") + "1+" + pset("DIRI"))
    J("nei_dir")
    L("nei_next")
    E(g("IDX") + "1+" + pset("IDX"))
    J("nei_cell")

    # Part 1: shortest path per robot. Official maps keep robots apart.
    L("part1")
    seti("R1", 0)
    seti("RI", 0)
    J("p1_robot")

    L("p1_robot")
    E(g("RI") + g("NROB") + "=")
    B("part2", "p1_start")

    L("p1_start")
    E(g("GEN") + "1+" + pset("GEN"))
    seti("QH", 0)
    seti("QT", 1)
    E(g("RI") + lit(RX) + "g" + pset("POS"))
    E(g("POS") + "0" + lit(QX) + "p")
    E("0" + "0" + lit(QD) + "p")
    E(g("GEN") + g("POS") + lit(VGEN) + "p")
    J("p1_bfs")

    L("p1_bfs")
    E(g("QH") + g("QT") + "=")
    B("p1_miss", "p1_pop")

    L("p1_pop")
    E(g("QH") + lit(QX) + "g" + pset("POS"))
    E(g("QH") + lit(QD) + "g" + pset("CD"))
    E(g("QH") + "1+" + pset("QH"))
    E(g("POS") + lit(GRID) + "g2=")
    B("p1_found", "p1_dirs")

    L("p1_found")
    E(g("R1") + g("CD") + "+" + pset("R1"))
    E(g("RI") + "1+" + pset("RI"))
    J("p1_robot")

    L("p1_dirs")
    seti("DIRI", 0)
    J("p1_dir")

    L("p1_dir")
    E(g("DIRI") + "4=")
    B("p1_bfs", "p1_step")

    L("p1_step")
    E(g("POS") + lit(NEI) + g("DIRI") + "-" + "g" + pset("NP"))
    E(g("DIRI") + "1+" + pset("DIRI"))
    E(g("NP") + "0(")
    B("p1_dir", "p1_seen")

    L("p1_seen")
    E(g("NP") + lit(VGEN) + "g" + g("GEN") + "=")
    B("p1_dir", "p1_enq")

    L("p1_enq")
    E(g("GEN") + g("NP") + lit(VGEN) + "p")
    E(g("NP") + g("QT") + lit(QX) + "p")
    E(g("CD") + "1+" + g("QT") + lit(QD) + "p")
    E(g("QT") + "1+" + pset("QT"))
    J("p1_dir")

    L("p1_miss")
    E(g("RI") + "1+" + pset("RI"))
    J("p1_robot")

    # Part 2: broadcast BFS.
    L("part2")
    E(g("GEN") + "1+" + pset("GEN"))
    seti("QH", 0)
    seti("QT", 1)
    seti("RI", 0)
    J("p2_seed")

    L("p2_seed")
    E(g("RI") + g("NROB") + "=")
    B("p2_seed_key", "p2_seed_one")

    L("p2_seed_one")
    E(g("RI") + lit(RX) + "g")
    E("0")
    E(lit(QPOS) + g("RI") + "-")
    E("p")
    E(g("RI") + lit(RX) + "g" + g("RI") + lit(CUR) + "p")
    E(g("RI") + "1+" + pset("RI"))
    J("p2_seed")

    L("p2_seed_key")
    E("0" + "0" + lit(QDEP) + "p")
    J("p2_key_cur")

    L("p2_key_cur")
    seti("KEY", 1)
    seti("RI", 0)
    J("p2_key_cur_loop")

    L("p2_key_cur_loop")
    E(g("RI") + g("NROB") + "=")
    B("p2_mark_start", "p2_key_cur_add")

    L("p2_key_cur_add")
    E(g("KEY") + g("CELLS") + "1+" + "*")
    E(g("RI") + lit(CUR) + "g+" + pset("KEY"))
    E(g("RI") + "1+" + pset("RI"))
    J("p2_key_cur_loop")

    L("p2_mark_start")
    seti("MODE", 0)
    J("hash")

    L("hash")
    E(g("KEY") + g("HSIZE") + "%" + pset("PROBE"))
    J("hash_loop")

    L("hash_loop")
    E(g("PROBE") + lit(HGEN) + "g" + g("GEN") + "=")
    B("hash_live", "hash_empty")

    L("hash_live")
    E(g("PROBE") + lit(HASH) + "g" + g("KEY") + "=")
    B("hash_seen", "hash_step")

    L("hash_step")
    E(g("PROBE") + "1+" + pset("PROBE"))
    E(g("PROBE") + g("HSIZE") + "=")
    B("hash_wrap", "hash_loop")

    L("hash_wrap")
    seti("PROBE", 0)
    J("hash_loop")

    L("hash_empty")
    E(g("KEY") + g("PROBE") + lit(HASH) + "p")
    E(g("GEN") + g("PROBE") + lit(HGEN) + "p")
    E(g("MODE") + "0=")
    B("p2_loop", "p2_enq")

    L("hash_seen")
    E(g("MODE") + "0=")
    B("p2_loop", "p2_next_dir")

    L("p2_enq")
    seti("RI", 0)
    J("p2_enq_loop")

    L("p2_enq_loop")
    E(g("RI") + g("NROB") + "=")
    B("p2_enq_done", "p2_enq_one")

    L("p2_enq_one")
    E(g("RI") + lit(NXT) + "g")
    E(g("QT"))
    E(lit(QPOS) + g("RI") + "-")
    E("p")
    E(g("RI") + "1+" + pset("RI"))
    J("p2_enq_loop")

    L("p2_enq_done")
    E(g("STEPS") + g("QT") + lit(QDEP) + "p")
    E(g("QT") + "1+" + pset("QT"))
    J("p2_next_dir")

    L("p2_loop")
    E(g("QH") + g("QT") + "=")
    B("p2_fail", "p2_pop")

    L("p2_pop")
    E(g("QH") + lit(QDEP) + "g" + pset("CD"))
    seti("RI", 0)
    seti("ALLS", 1)
    J("p2_load")

    L("p2_load")
    E(g("RI") + g("NROB") + "=")
    B("p2_goal", "p2_load_one")

    L("p2_load_one")
    E(g("QH") + lit(QPOS) + g("RI") + "-" + "g" + pset("POS"))
    E(g("POS") + g("RI") + lit(CUR) + "p")
    E(g("POS") + lit(GRID) + "g2=")
    B("p2_load_next", "p2_load_miss")

    L("p2_load_miss")
    seti("ALLS", 0)
    J("p2_load_next")

    L("p2_load_next")
    E(g("RI") + "1+" + pset("RI"))
    J("p2_load")

    L("p2_goal")
    E(g("ALLS") + "0=")
    B("p2_expand", "p2_success")

    L("p2_success")
    E(g("CD") + pset("R2"))
    J("score")

    L("p2_expand")
    E(g("QH") + "1+" + pset("QH"))
    E(g("CD") + "1+" + pset("STEPS"))
    seti("DIRI", 0)
    J("p2_dir")

    L("p2_dir")
    E(g("DIRI") + "4=")
    B("p2_loop", "p2_move")

    L("p2_move")
    seti("RI", 0)
    J("p2_move_loop")

    L("p2_move_loop")
    E(g("RI") + g("NROB") + "=")
    B("p2_collide", "p2_move_one")

    L("p2_move_one")
    E(g("RI") + lit(CUR) + "g" + pset("POS"))
    E(g("POS") + lit(NEI) + g("DIRI") + "-" + "g" + pset("NP"))
    E(g("NP") + "0(")
    B("p2_stay", "p2_go")

    L("p2_stay")
    E(g("POS") + g("RI") + lit(NXT) + "p")
    J("p2_move_next")

    L("p2_go")
    E(g("NP") + g("RI") + lit(NXT) + "p")
    J("p2_move_next")

    L("p2_move_next")
    E(g("RI") + "1+" + pset("RI"))
    J("p2_move_loop")

    L("p2_collide")
    seti("RI", 0)
    J("p2_ci")

    L("p2_ci")
    E(g("RI") + g("NROB") + "=")
    B("p2_key_nxt", "p2_cjset")

    L("p2_cjset")
    E(g("RI") + "1+" + pset("RJ"))
    J("p2_cj")

    L("p2_cj")
    E(g("RJ") + g("NROB") + "=")
    B("p2_cinext", "p2_ccmp")

    L("p2_ccmp")
    E(g("RI") + lit(NXT) + "g" + g("RJ") + lit(NXT) + "g=")
    B("p2_next_dir", "p2_cjnext")

    L("p2_cjnext")
    E(g("RJ") + "1+" + pset("RJ"))
    J("p2_cj")

    L("p2_cinext")
    E(g("RI") + "1+" + pset("RI"))
    J("p2_ci")

    L("p2_key_nxt")
    seti("KEY", 1)
    seti("RI", 0)
    J("p2_key_nxt_loop")

    L("p2_key_nxt_loop")
    E(g("RI") + g("NROB") + "=")
    B("p2_probe_new", "p2_key_nxt_add")

    L("p2_key_nxt_add")
    E(g("KEY") + g("CELLS") + "1+" + "*")
    E(g("RI") + lit(NXT) + "g+" + pset("KEY"))
    E(g("RI") + "1+" + pset("RI"))
    J("p2_key_nxt_loop")

    L("p2_probe_new")
    seti("MODE", 1)
    J("hash")

    L("p2_next_dir")
    E(g("DIRI") + "1+" + pset("DIRI"))
    J("p2_dir")

    L("p2_fail")
    seti("R2", 0)
    J("score")

    L("score")
    E(g("P1") + g("R1") + "*" + pset("P1"))
    E(g("P2") + g("R2") + "*" + pset("P2"))
    J("region")

    L("done")
    E(g("P1") + "n" + lit(10) + "o" + g("P2") + "n" + lit(10) + "o;")
    return a


def main():
    asm = build()
    out = Path(__file__).resolve().parents[1] / "day10.fish"
    out.write_text(asm.render())
    print(f"wrote {out} ({len(asm.rows)} rows)")


if __name__ == "__main__":
    main()
