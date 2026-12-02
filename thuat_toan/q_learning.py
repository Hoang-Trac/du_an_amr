"""Tra bảng Q để chọn xe trong các yêu cầu đang xung đột."""

from bisect import bisect_right
import json
from math import isfinite
from pathlib import Path
from random import Random


class ChonXeTheoQ:
    def __init__(self, nguong_cho=(1.0, 4.0), nguong_qua_nut=(3.0, 5.0), hat_giong=42):
        self.nguong_cho = tuple(nguong_cho)
        self.nguong_qua_nut = tuple(nguong_qua_nut)
        self.bang_q = {}
        self._ngau_nhien = Random(hat_giong)

    @classmethod
    def doc(cls, duong_dan, hat_giong=42):
        du_lieu = json.loads(Path(duong_dan).read_text(encoding="utf-8"))
        if du_lieu == {}:
            return cls(hat_giong=hat_giong)
        if du_lieu["version"] != 1:
            raise ValueError("Phiên bản bảng Q chưa được hỗ trợ.")

        mo_hinh = cls(du_lieu["wait_bins_seconds"], du_lieu["crossing_bins_seconds"], hat_giong)
        for trang_thai, hang in du_lieu["q"]:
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
        if hang is not None:
            q_tot = max((q for q in hang if q is not None), default=None)
            if q_tot is not None:
                cac_chi_so_tot = [i for i, q in enumerate(hang) if q == q_tot]
                return self._ngau_nhien.choice(cac_chi_so_tot)

        # Chưa có điểm để so sánh thì chọn trong nhóm hợp lệ.
        return self._ngau_nhien.randrange(trang_thai[0])

