"""Lập tuyến A* trên lưới ô nhỏ của kho."""

from heapq import heappop, heappush
from itertools import count
from math import ceil, floor, inf, isfinite


CAC_HUONG_DI = ((1, 0), (0, 1), (0, -1), (-1, 0))


def _khoang_cach_manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def _cac_o_trong_vung(o_goc, rong, cao):
    cot, hang = o_goc
    return {(x, y) for x in range(cot, cot + rong) for y in range(hang, hang + cao)}


class LapTuyenASao:
    def __init__(self, ban_do):
        self.ban_do = ban_do
        self._o_sat_tam_lay = {}
        for diem in ban_do.khu_lay_hang["cac_diem"]:
            x, y = diem["tam_o"]
            if x != int(x):
                self._o_sat_tam_lay[(x, y)] = ((floor(x), y), (ceil(x), y))
            elif y != int(y):
                self._o_sat_tam_lay[(x, y)] = ((x, floor(y)), (x, ceil(y)))

        self._bai_theo_o = {}
        self._buoc_bai_do = set()
        for bai in ban_do.bai_do["cac_cho_do"]:
            for o in _cac_o_trong_vung(bai["o_goc"], bai["rong"], bai["cao"]):
                self._bai_theo_o[o] = bai["ma"]
            # Xe vào ô dừng ở làn dưới và rời bãi bằng ô bên làn trên.
            self._buoc_bai_do.add((tuple(bai["o_vao"]), tuple(bai["o_dung"])))
            self._buoc_bai_do.add((tuple(bai["o_dung"]), tuple(bai["o_xuat_phat"])))
            self._buoc_bai_do.add((tuple(bai["o_xuat_phat"]), tuple(bai["o_ra"])))

        self._tram_theo_o = {}
        self._o_cho_theo_tram = {}
        self._cua_ra = {}
        self._loi_ra_ngoai = {}
        rong, cao = ban_do.khu_giao_hang["kich_thuoc_vung_o"]
        for tram in ban_do.khu_giao_hang["cac_tram"]:
            ma = tram["ma"]
            for o in _cac_o_trong_vung(tram["o_goc_giao"], rong, cao):
                self._tram_theo_o[o] = ma
            self._o_cho_theo_tram[ma] = _cac_o_trong_vung(tram["o_goc_cho"], rong, cao)
            vung_ra = _cac_o_trong_vung(tram["o_goc_ra"], rong, cao)
            # Ch?n c?p ? chung c?nh, g?n g?c v?ng ra nh?t ?? c? ??nh c?a.
            cac_cap = [(trong, ngoai) for trong in _cac_o_trong_vung(tram["o_goc_giao"], rong, cao)
                       for ngoai in vung_ra if _khoang_cach_manhattan(trong, ngoai) == 1]
            trong, ngoai = min(cac_cap, key=lambda cap: (_khoang_cach_manhattan(cap[1], tram["o_goc_ra"]), cap))
            self._cua_ra[ma] = trong
            self._loi_ra_ngoai[ngoai] = trong

    def cac_o_cho_tram(self, ma_tram):
        return tuple(sorted(self._o_cho_theo_tram[ma_tram]))

    def tim_duong(self, o_bat_dau, o_dich, o_cam_them=()):
        """Trả về tuyến và quãng đường theo mét. Trả None nếu tuyến bị chặn."""
        dau, dich = tuple(o_bat_dau), tuple(o_dich)
        o_cam = {tuple(o) for o in o_cam_them}
        if not self._diem_di_duoc(dau, ()) or not self._diem_di_duoc(dich, o_cam):
            return None

        bai_duoc_phep = {self._bai_theo_o.get(dau), self._bai_theo_o.get(dich)}
        tram_duoc_phep = {self._tram_theo_o.get(dau), self._tram_theo_o.get(dich)}

        # g và h tính theo cạnh ô nhỏ. Đoạn từ làn vào tâm điểm lấy dài nửa ô.
        thu_tu = count()
        h_dau = _khoang_cach_manhattan(dau, dich)
        hang_cho = [(h_dau, h_dau, next(thu_tu), dau, 0.0)]
        chi_phi = {dau: 0.0}
        o_truoc = {}

        while hang_cho:
            _, _, _, hien_tai, g = heappop(hang_cho)
            if g != chi_phi[hien_tai]:
                continue
            if hien_tai == dich:
                cac_o = [dich]
                while cac_o[-1] != dau:
                    cac_o.append(o_truoc[cac_o[-1]])
                cac_o.reverse()
                return {
                    "cac_o": cac_o,
                    "cac_diem_met": [self.ban_do.tam_o_sang_met(o) for o in cac_o],
                    "quang_duong_met": g * self.ban_do.canh_o_met,
                }

            for o in self._cac_o_ke(hien_tai, dich):
                if not self._diem_di_duoc(o, o_cam):
                    continue
                if not self._qua_loi_phuc_vu(hien_tai, o, bai_duoc_phep, tram_duoc_phep):
                    continue
                if not self._dung_lan(hien_tai, o):
                    continue

                g_moi = g + _khoang_cach_manhattan(hien_tai, o)
                if g_moi >= chi_phi.get(o, inf):
                    continue
                chi_phi[o] = g_moi
                o_truoc[o] = hien_tai
                h = _khoang_cach_manhattan(o, dich)
                heappush(hang_cho, (g_moi + h, h, next(thu_tu), o, g_moi))
        return None

    def _diem_di_duoc(self, o, o_cam):
        if o in o_cam:
            return False
        if o in self._o_sat_tam_lay:
            # Thân xe ở tâm lấy hàng chiếm phần của cả hai ô nhỏ kề nhau.
            return all(p not in o_cam and self.ban_do.o_di_duoc(p)
                       for p in self._o_sat_tam_lay[o])
        return (all(isfinite(v) and v == floor(v) for v in o)
                and self.ban_do.o_di_duoc(o))

    def _cac_o_ke(self, o, dich):
        if o in self._o_sat_tam_lay:
            yield from self._o_sat_tam_lay[o]
            return

        x, y = o
        for dx, dy in CAC_HUONG_DI:
            yield x + dx, y + dy
        if o in self._o_sat_tam_lay.get(dich, ()):
            yield dich

    def _qua_loi_phuc_vu(self, dau, tiep_theo, bai_duoc_phep, tram_duoc_phep):
        bai = self._bai_theo_o.get(dau) or self._bai_theo_o.get(tiep_theo)
        if bai is not None:
            return bai in bai_duoc_phep and (dau, tiep_theo) in self._buoc_bai_do

        tram_dau = self._tram_theo_o.get(dau)
        tram_sau = self._tram_theo_o.get(tiep_theo)
        if tiep_theo in self._loi_ra_ngoai:
            return dau == self._loi_ra_ngoai[tiep_theo]
        if tram_dau == tram_sau:
            return True
        if tram_dau is not None:
            return False
        return tram_sau in tram_duoc_phep and tiep_theo != self._cua_ra[tram_sau]

    def tuyen_den_tram(self, dau, ma_tram, o_cam=()):
        tot_nhat = None
        for o, ma in self._tram_theo_o.items():
            if ma == ma_tram and o != self._cua_ra[ma]:
                tuyen = self.tim_duong(dau, o, o_cam_them=o_cam)
                if tuyen and (tot_nhat is None or tuyen["quang_duong_met"] < tot_nhat["quang_duong_met"]):
                    tot_nhat = tuyen
        return tot_nhat

    def _dung_lan(self, dau, tiep_theo):
        # Cho xe nối trực tiếp từ ô kề tới tâm của điểm lấy đang phục vụ.
        if dau in self._o_sat_tam_lay or tiep_theo in self._o_sat_tam_lay:
            return True
        if (self.ban_do.quy_tac_tai_o(dau) != "bam_phai"
                and self.ban_do.quy_tac_tai_o(tiep_theo) != "bam_phai"):
            return True

        cot, hang = dau
        cot_moi, hang_moi = tiep_theo
        cot_goc, hang_goc = self.ban_do.giao_thong["khu_ke"]["o_goc"]
        if cot_moi > cot:  # Đi về Đông dùng hàng dưới của cặp làn.
            return (hang - hang_goc) % 2 == 0
        if cot_moi < cot:  # Đi về Tây dùng hàng trên.
            return (hang - hang_goc) % 2 == 1
        if hang_moi > hang:  # Đi về Bắc dùng cột bên phải.
            return (cot - cot_goc) % 2 == 1
        return (cot - cot_goc) % 2 == 0  # Đi về Nam dùng cột bên trái.
