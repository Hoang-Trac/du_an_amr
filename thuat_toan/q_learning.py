"""Chọn xe qua nút và học từ thời gian chờ phát sinh."""

from bisect import bisect_right
import json
from math import isfinite
from os import replace
from pathlib import Path
from random import Random
from tempfile import NamedTemporaryFile
from warnings import warn


class ChonXeTheoQ:
    def __init__(self, nguong_cho=(1.0, 4.0), nguong_qua_nut=(3.0, 5.0), hat_giong=42):
        self.nguong_cho = tuple(nguong_cho)
        self.nguong_qua_nut = tuple(nguong_qua_nut)
        self.bang_q = {}
        self.dang_hoc = False
        self._duong_dan = None
        self._can_luu = False
        self._loi_luu = None
        self._ngau_nhien = Random(hat_giong)

    @classmethod
    def doc(cls, duong_dan, hat_giong=42, *, hoc=False):
        duong_dan = Path(duong_dan).resolve()
        du_lieu = json.loads(duong_dan.read_text(encoding="utf-8"))
        if du_lieu and du_lieu["version"] != 1:
            raise ValueError("Phiên bản bảng Q chưa được hỗ trợ.")

        mo_hinh = cls(du_lieu["wait_bins_seconds"], du_lieu["crossing_bins_seconds"], hat_giong) if du_lieu else cls(hat_giong=hat_giong)
        mo_hinh.dang_hoc = hoc
        mo_hinh._duong_dan = duong_dan
        for trang_thai, hang in du_lieu.get("q", ()):
            so_xe = trang_thai[0]
            if (so_xe not in (2, 3, 4) or len(trang_thai) != 2 + 3 * so_xe
                    or len(hang) != so_xe or any(q is not None and not isfinite(q) for q in hang)):
                raise ValueError("Có hàng không hợp lệ trong bảng Q.")
            mo_hinh.bang_q[tuple(trang_thai)] = hang
        return mo_hinh

    def ma_hoa(self, giay_da_cho, giay_qua_nut_uoc_tinh, so_xe_phia_sau, cac_cap_xung_dot):
        """Các danh sách cùng theo thứ tự lúc xin quyền, rồi theo mã xe."""
        so_xe = len(giay_da_cho)
        if (so_xe not in (2, 3, 4) or len(giay_qua_nut_uoc_tinh) != so_xe
                or len(so_xe_phia_sau) != so_xe):
            raise ValueError("Cần thông tin nhất quán cho 2 đến 4 ứng viên.")

        dac_trung = []
        for giay_cho, giay_qua, so_xe_sau in zip(giay_da_cho, giay_qua_nut_uoc_tinh, so_xe_phia_sau):
            dac_trung.extend((
                bisect_right(self.nguong_cho, giay_cho),
                bisect_right(self.nguong_qua_nut, giay_qua),
                so_xe_sau,
            ))

        # Giữ cách mã hóa cũ cho bảng đã huấn luyện với 2 đến 4 xe.
        do_rong = max(3, so_xe)
        ma_xung_dot = 0
        for i, j in cac_cap_xung_dot:
            if not 0 <= i < j < so_xe:
                raise ValueError("Cặp xung đột phải là hai chỉ số ứng viên tăng dần.")
            ma_xung_dot |= 1 << (i * do_rong + j)
        return (so_xe, ma_xung_dot, *dac_trung)

    def chon(self, trang_thai):
        """Trả chỉ số xe trong nhóm ứng viên đã được kiểm tra an toàn."""
        hang = self.bang_q.get(trang_thai)
        if self.dang_hoc:
            hang = self.bang_q.setdefault(trang_thai, [None] * trang_thai[0])
            chua_thu = [i for i, q in enumerate(hang) if q is None]
            if chua_thu:
                return self._ngau_nhien.choice(chua_thu)
            if self._ngau_nhien.random() < 0.10:
                return self._ngau_nhien.randrange(trang_thai[0])
            return hang.index(max(hang))
        if hang is not None:
            q_tot = max((q for q in hang if q is not None), default=None)
            if q_tot is not None:
                cac_chi_so_tot = [i for i, q in enumerate(hang) if q == q_tot]
                return self._ngau_nhien.choice(cac_chi_so_tot)

        # Chưa có điểm để so sánh thì chọn trong nhóm hợp lệ.
        return self._ngau_nhien.randrange(trang_thai[0])

    def cap_nhat_q(self, trang_thai, hanh_dong, giay_cho_them, trang_thai_sau=None):
        if not self.dang_hoc:
            return
        hang_sau = self.bang_q.get(trang_thai_sau, ())
        q_tiep = max((q for q in hang_sau if q is not None), default=0.0)
        muc_tieu = -giay_cho_them + q_tiep
        hang = self.bang_q[trang_thai]
        q_cu = hang[hanh_dong]
        hang[hanh_dong] = muc_tieu if q_cu is None else q_cu + 0.12 * (muc_tieu - q_cu)
        self._can_luu = True

    def luu_neu_can(self):
        if not self._can_luu or self._duong_dan is None:
            return
        tep_tam = None
        try:
            with NamedTemporaryFile(mode="w", encoding="utf-8", dir=self._duong_dan.parent,
                                    prefix=".bang_q-", suffix=".tmp", delete=False) as tep:
                tep_tam = Path(tep.name)
                tep.write('{\n  "version": 1,\n')
                tep.write(f'  "wait_bins_seconds": {json.dumps(self.nguong_cho)},\n')
                tep.write(f'  "crossing_bins_seconds": {json.dumps(self.nguong_qua_nut)},\n')
                tep.write('  "q": [')
                cac_hang = (json.dumps((s, q), allow_nan=False) for s, q in sorted(self.bang_q.items()))
                tep.write('\n    ' + ',\n    '.join(cac_hang))
                tep.write('\n  ]\n}\n')
            replace(tep_tam, self._duong_dan)
        except OSError as loi:
            if self._loi_luu != str(loi):
                warn(f"Chưa lưu được bảng Q: {loi}", RuntimeWarning)
            self._loi_luu = str(loi)
            return
        finally:
            if tep_tam is not None:
                tep_tam.unlink(missing_ok=True)
        self._loi_luu = None
        self._can_luu = False
