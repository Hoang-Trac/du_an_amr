"""Cấp quyền qua nút giao theo tuyến A* và bảng Q."""

from dataclasses import dataclass
from itertools import combinations
from math import dist, hypot, isfinite


@dataclass(frozen=True)
class LuotQuaNut:
    ma_nut: str
    chi_so_vao: int
    chi_so_ra: int
    o_ra: tuple
    cac_diem_met: tuple
    huong_vao: tuple
    huong_ra: tuple

    @property
    def diem_cho_met(self):
        return self.cac_diem_met[0]


@dataclass
class _YeuCau:
    luot: LuotQuaNut
    luc_xin: float
    giay_qua_nut_uoc_tinh: float
    vi_tri_met: tuple
    da_vao: bool = False


def _chieu_len_huong(diem, moc, huong):
    return (diem[0] - moc[0]) * huong[0] + (diem[1] - moc[1]) * huong[1]


def _khoang_cach_hai_doan(a, b, c, d):
    # Mỗi đoạn A* song song với một trục, nên chỉ cần đo khe hở theo hai trục.
    dx = max(min(a[0], b[0]) - max(c[0], d[0]), min(c[0], d[0]) - max(a[0], b[0]), 0)
    dy = max(min(a[1], b[1]) - max(c[1], d[1]), min(c[1], d[1]) - max(a[1], b[1]), 0)
    return hypot(dx, dy)


class QuanLyNutGiao:
    TAM_XIN_QUYEN_MET = 0.45

    def __init__(self, ban_do, bo_chon_q, duong_kinh_met=0.50, khoang_ho_an_toan_met=0.10):
        if (not isfinite(duong_kinh_met) or duong_kinh_met <= 0
                or not isfinite(khoang_ho_an_toan_met) or khoang_ho_an_toan_met < 0):
            raise ValueError("Kích thước xe và khoảng hở không hợp lệ.")
        self.ban_do = ban_do
        self.bo_chon_q = bo_chon_q
        self.ban_kinh_met = duong_kinh_met / 2
        self.khoang_cach_tim_xe_met = duong_kinh_met + khoang_ho_an_toan_met
        self._vung_nut = {}
        canh = ban_do.canh_o_met
        for nut in ban_do.giao_thong["nut_giao"]:
            x, y = nut["o_goc"]
            self._vung_nut[nut["ma"]] = (
                x * canh, y * canh, (x + nut["rong"]) * canh, (y + nut["cao"]) * canh,
            )
        self._dang_cho = {}
        self._dang_giu_quyen = {}

    def cac_luot_qua(self, tuyen):
        """Tách các đoạn vào và ra từng nút từ kết quả của A*."""
        cac_o = tuyen["cac_o"]
        cac_diem = tuyen["cac_diem_met"]
        cac_ma_nut = [self.ban_do.nut_tai_o(o) for o in cac_o]
        cac_luot = []
        i = 0
        while i < len(cac_o):
            ma_nut = cac_ma_nut[i]
            if ma_nut is None:
                i += 1
                continue

            j = i + 1
            while j < len(cac_o) and cac_ma_nut[j] == ma_nut:
                j += 1
            if i == 0 or j == len(cac_o) or cac_ma_nut[i - 1] is not None or cac_ma_nut[j] is not None:
                raise ValueError(f"Tuyến qua {ma_nut} cần ô tiếp cận và ô ra ngoài nút.")

            huong_vao = tuple(sau - truoc for truoc, sau in zip(cac_o[i - 1], cac_o[i]))
            huong_ra = tuple(sau - truoc for truoc, sau in zip(cac_o[j - 1], cac_o[j]))
            cac_luot.append(LuotQuaNut(
                ma_nut, i, j, tuple(cac_o[j]), tuple(cac_diem[i - 1:j + 1]), huong_vao, huong_ra,
            ))
            i = j
        return tuple(cac_luot)

    def xin_quyen(self, ma_xe, luot, vi_tri_met, luc_giay, van_toc_uoc_tinh_m_s=0.85):
        """Ghi nhận một lần xin quyền khi xe đang áp sát cửa vào trên tuyến."""
        if ma_xe in self._dang_cho or ma_xe in self._dang_giu_quyen:
            return False
        if (not isfinite(luc_giay) or luc_giay < 0
                or not isfinite(van_toc_uoc_tinh_m_s) or van_toc_uoc_tinh_m_s <= 0):
            raise ValueError("Thời điểm xin quyền và tốc độ ước tính phải hợp lệ.")

        canh = self.ban_do.canh_o_met
        dx, dy = luot.huong_vao
        do_doc = _chieu_len_huong(vi_tri_met, luot.diem_cho_met, luot.huong_vao)
        do_ngang = _chieu_len_huong(vi_tri_met, luot.diem_cho_met, (-dy, dx))
        if not (-self.TAM_XIN_QUYEN_MET <= do_doc <= canh / 2 and abs(do_ngang) < canh / 2):
            return False
        if self._than_cham_nut(luot.ma_nut, vi_tri_met):
            raise ValueError(f"{ma_xe} đã chạm nút trước khi xin quyền.")

        cac_diem = luot.cac_diem_met
        quang_duong = sum(dist(a, b) for a, b in zip(cac_diem, cac_diem[1:]))
        self._dang_cho[ma_xe] = _YeuCau(luot, luc_giay, quang_duong / van_toc_uoc_tinh_m_s, tuple(vi_tri_met))
        return True

    def diem_cho(self, ma_xe):
        yeu_cau = self._dang_cho.get(ma_xe)
        return None if yeu_cau is None else yeu_cau.luot.diem_cho_met

    def co_quyen(self, ma_xe, ma_nut):
        yeu_cau = self._dang_giu_quyen.get(ma_xe)
        return yeu_cau is not None and yeu_cau.luot.ma_nut == ma_nut

    def huy_yeu_cau(self, ma_xe):
        """Bỏ yêu cầu đang chờ khi tuyến đổi, giữ quyền đã cấp cho xe."""
        return self._dang_cho.pop(ma_xe, None) is not None

    def cap_quyen(self, luc_giay, loi_ra_con_trong):
        """Xét từng nút và trả về mã các xe vừa được cấp quyền.

        loi_ra_con_trong(ma_xe, luot) do mô phỏng cung cấp để kiểm tra xe hoặc
        vật cản tại cửa ra. Gọi sau khi đã nhận yêu cầu của mọi xe trong nhịp.
        """
        vua_cap = []
        for ma_nut in self._vung_nut:
            theo_lan = {}
            for ma_xe, yeu_cau in self._dang_cho.items():
                if yeu_cau.luot.ma_nut == ma_nut and yeu_cau.luc_xin <= luc_giay:
                    theo_lan.setdefault(yeu_cau.luot.huong_vao, []).append(ma_xe)

            ung_vien = []
            for lan in theo_lan.values():
                ma_xe = max(lan, key=self._vi_tri_doc_lan)
                if self._du_dieu_kien(ma_xe, loi_ra_con_trong):
                    ung_vien.append(ma_xe)
            ung_vien.sort(key=lambda xe: (self._dang_cho[xe].luc_xin, xe))

            while ung_vien:
                cac_luot = [self._dang_cho[xe].luot for xe in ung_vien]
                xung_dot = tuple((i, j) for i, j in combinations(range(len(ung_vien)), 2)
                                 if self._xung_dot(cac_luot[i], cac_luot[j]))
                tranh_luot = {i for cap in xung_dot for i in cap}
                chi_so_chon = [i for i in range(len(ung_vien)) if i not in tranh_luot]
                if not chi_so_chon:
                    cac_yeu_cau = [self._dang_cho[xe] for xe in ung_vien]
                    trang_thai = self.bo_chon_q.ma_hoa(
                        [luc_giay - yc.luc_xin for yc in cac_yeu_cau],
                        [yc.giay_qua_nut_uoc_tinh for yc in cac_yeu_cau],
                        [len(theo_lan[yc.luot.huong_vao]) - 1 for yc in cac_yeu_cau],
                        xung_dot,
                    )
                    chi_so_chon = [self.bo_chon_q.chon(trang_thai)]

                for i in chi_so_chon:
                    ma_xe = ung_vien[i]
                    self._dang_giu_quyen[ma_xe] = self._dang_cho.pop(ma_xe)
                    vua_cap.append(ma_xe)
                bi_loai = set(chi_so_chon)
                for i, j in xung_dot:
                    if i in chi_so_chon or j in chi_so_chon:
                        bi_loai.update((i, j))
                ung_vien = [xe for i, xe in enumerate(ung_vien) if i not in bi_loai]
        return tuple(vua_cap)

    def cap_nhat_vi_tri(self, ma_xe, vi_tri_met):
        """Trả True nếu đuôi xe đã qua cửa ra và quyền vừa được trả."""
        if ma_xe in self._dang_cho:
            yeu_cau = self._dang_cho[ma_xe]
            if self._than_cham_nut(yeu_cau.luot.ma_nut, vi_tri_met):
                raise ValueError(f"{ma_xe} chạm nút khi chưa có quyền.")
            yeu_cau.vi_tri_met = tuple(vi_tri_met)

        yeu_cau = self._dang_giu_quyen.get(ma_xe)
        if yeu_cau is None:
            return False

        luot = yeu_cau.luot
        if self._than_cham_nut(luot.ma_nut, vi_tri_met):
            yeu_cau.da_vao = True
            return False
        do_ra = _chieu_len_huong(vi_tri_met, luot.cac_diem_met[-1], luot.huong_ra)
        if yeu_cau.da_vao and do_ra + self.ban_do.canh_o_met / 2 > self.ban_kinh_met:
            del self._dang_giu_quyen[ma_xe]
            return True
        return False

    def _vi_tri_doc_lan(self, ma_xe):
        yeu_cau = self._dang_cho[ma_xe]
        return _chieu_len_huong(yeu_cau.vi_tri_met, yeu_cau.luot.diem_cho_met, yeu_cau.luot.huong_vao)

    def _du_dieu_kien(self, ma_xe, loi_ra_con_trong):
        luot = self._dang_cho[ma_xe].luot
        return (self.ban_do.o_di_duoc(luot.o_ra) and loi_ra_con_trong(ma_xe, luot)
                and all(not self._xung_dot(luot, yc.luot) for yc in self._dang_giu_quyen.values()
                        if yc.luot.ma_nut == luot.ma_nut))

    def _than_cham_nut(self, ma_nut, vi_tri_met):
        x, y = vi_tri_met
        trai, duoi, phai, tren = self._vung_nut[ma_nut]
        return hypot(max(trai - x, 0, x - phai), max(duoi - y, 0, y - tren)) <= self.ban_kinh_met

    def _xung_dot(self, a, b):
        if a.huong_vao == b.huong_vao or a.huong_ra == b.huong_ra:
            return True
        return any(_khoang_cach_hai_doan(p, q, r, s) <= self.khoang_cach_tim_xe_met + 1e-9
                   for p, q in zip(a.cac_diem_met, a.cac_diem_met[1:])
                   for r, s in zip(b.cac_diem_met, b.cac_diem_met[1:]))

