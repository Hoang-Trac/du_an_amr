"""GA phân nhiệm robot theo quãng đường A* và thời điểm xe có thể nhận việc."""

from math import inf, isfinite
from random import Random


class _BoTinhChiPhi:
    """Dùng lại chi phí chặng A* trong cùng một lần phân nhiệm."""

    def __init__(self, lap_tuyen, diem_theo_don, moc_theo_xe, bay_gio_giay,
                 van_toc_m_s, giay_phuc_vu):
        self.lap_tuyen = lap_tuyen
        self.diem_theo_don = diem_theo_don
        self.moc_theo_xe = moc_theo_xe
        self.bay_gio_giay = bay_gio_giay
        self.van_toc_m_s = van_toc_m_s
        self.giay_phuc_vu = giay_phuc_vu
        self._do_dai_da_tinh = {}
        self._lich_xe_da_tinh = {}

    def _do_dai_chang(self, dau, dich):
        khoa = (dau, dich)
        if khoa not in self._do_dai_da_tinh:
            tuyen = self.lap_tuyen.tim_duong(dau, dich)
            self._do_dai_da_tinh[khoa] = inf if tuyen is None else tuyen["quang_duong_met"]
        return self._do_dai_da_tinh[khoa]

    def tinh_xe(self, ma_xe, cac_ma_don):
        if not cac_ma_don:
            return self.bay_gio_giay, 0.0
        khoa = (ma_xe, tuple(cac_ma_don))
        if khoa in self._lich_xe_da_tinh:
            return self._lich_xe_da_tinh[khoa]

        vi_tri, luc_ranh_giay = self.moc_theo_xe[ma_xe]
        quang_duong = 0.0
        for i, ma_don in enumerate(cac_ma_don):
            diem_lay, o_cho, o_giao, o_thoat = self.diem_theo_don[ma_don]
            quang_duong += self._do_dai_chang(vi_tri, diem_lay)
            quang_duong += self._do_dai_chang(diem_lay, o_cho)
            quang_duong += self._do_dai_chang(o_cho, o_giao)
            if i + 1 < len(cac_ma_don):
                # Xe cần ra khỏi vùng giao trước khi đi lấy đơn kế tiếp.
                quang_duong += self._do_dai_chang(o_giao, o_thoat)
                vi_tri = o_thoat

        luc_giao_cuoi = luc_ranh_giay + quang_duong / self.van_toc_m_s
        luc_giao_cuoi += len(cac_ma_don) * self.giay_phuc_vu
        ket_qua = luc_giao_cuoi, quang_duong
        self._lich_xe_da_tinh[khoa] = ket_qua
        return ket_qua

    def cham(self, phuong_an):
        thoi_gian_cuoi = self.bay_gio_giay
        tong_quang_duong = 0.0
        for ma_xe, cac_ma_don in phuong_an.items():
            luc_giao, quang_duong = self.tinh_xe(ma_xe, cac_ma_don)
            thoi_gian_cuoi = max(thoi_gian_cuoi, luc_giao)
            tong_quang_duong += quang_duong
        return thoi_gian_cuoi, tong_quang_duong


class PhanNhiemGA:
    def __init__(self, lap_tuyen, so_ca_the=50, so_the_he=100, hat_giong=42,
                 van_toc_uoc_tinh_m_s=0.85, giay_lay_hang=0.70, giay_giao_hang=1.05):
        if so_ca_the < 4 or so_the_he < 1:
            raise ValueError("GA cần ít nhất 4 cá thể và 1 thế hệ.")
        if not isfinite(van_toc_uoc_tinh_m_s) or van_toc_uoc_tinh_m_s <= 0:
            raise ValueError("Vận tốc ước tính phải là số dương.")
        if any(not isfinite(t) or t < 0 for t in (giay_lay_hang, giay_giao_hang)):
            raise ValueError("Thời gian lấy và giao phải là số hữu hạn, không âm.")

        self.lap_tuyen = lap_tuyen
        self.so_ca_the = so_ca_the
        self.so_the_he = so_the_he
        self.hat_giong = hat_giong
        self.van_toc_uoc_tinh_m_s = van_toc_uoc_tinh_m_s
        self.giay_phuc_vu = giay_lay_hang + giay_giao_hang

    def _chuan_bi(self, cac_don, cac_moc_xe, bay_gio_giay):
        if not isfinite(bay_gio_giay) or bay_gio_giay < 0:
            raise ValueError("Giờ mô phỏng phải là số hữu hạn, không âm.")

        moc_theo_xe = {}
        for moc in sorted(cac_moc_xe, key=lambda m: m["ma_xe"]):
            ma_xe = moc["ma_xe"]
            luc_ranh = moc["luc_ranh_giay"]
            if ma_xe in moc_theo_xe or not isfinite(luc_ranh) or luc_ranh < 0:
                raise ValueError("Mã xe phải duy nhất và thời điểm rảnh phải hợp lệ.")
            moc_theo_xe[ma_xe] = (tuple(moc["o_bat_dau"]), max(bay_gio_giay, luc_ranh))

        ban_do = self.lap_tuyen.ban_do
        diem_lay = {d["ma"]: tuple(d["tam_o"]) for d in ban_do.khu_lay_hang["cac_diem"]}
        tram_giao = {t["ma"]: t for t in ban_do.khu_giao_hang["cac_tram"]}
        diem_theo_don = {}
        for don in sorted(cac_don, key=lambda d: d.ma_don):
            if not don.co_the_phan_lai() or don.luc_tao_giay > bay_gio_giay:
                continue
            if don.ma_don in diem_theo_don:
                raise ValueError(f"Trùng mã đơn {don.ma_don}.")
            if don.ma_diem_lay not in diem_lay or don.ma_tram_giao not in tram_giao:
                raise ValueError(f"Điểm lấy hoặc trạm giao của {don.ma_don} không tồn tại.")
            tram = tram_giao[don.ma_tram_giao]
            o_giao = tuple(tram["o_goc_giao"])
            cac_o_cho = []
            for o_cho in self.lap_tuyen.cac_o_cho_tram(don.ma_tram_giao):
                tuyen_cho = self.lap_tuyen.tim_duong(diem_lay[don.ma_diem_lay], o_cho)
                if tuyen_cho is not None and self.lap_tuyen.tim_duong(o_cho, o_giao) is not None:
                    cac_o_cho.append((tuyen_cho["quang_duong_met"], o_cho))
            if not cac_o_cho:
                raise ValueError(f"Trạm {don.ma_tram_giao} không có ô chờ tới được.")
            _, o_cho = min(cac_o_cho)
            diem_theo_don[don.ma_don] = (
                diem_lay[don.ma_diem_lay],
                o_cho,
                o_giao,
                tuple(tram["o_goc_thoat"]),
            )

        bo_tinh = _BoTinhChiPhi(
            self.lap_tuyen, diem_theo_don, moc_theo_xe, bay_gio_giay,
            self.van_toc_uoc_tinh_m_s, self.giay_phuc_vu,
        )
        return tuple(moc_theo_xe), tuple(diem_theo_don), bo_tinh

    def phan_nhiem(self, cac_don, cac_moc_xe, bay_gio_giay=0.0):
        """Lập lịch các đơn chưa bắt đầu mà không thay đổi đối tượng DonHang.

        Mỗi mốc xe có ma_xe, o_bat_dau và luc_ranh_giay. Với xe bận,
        o_bat_dau là vị trí dự kiến sau khi hoàn tất đơn hiện tại.
        Các mốc thời gian được tính từ lúc bắt đầu mô phỏng.
        Kết quả là lịch các mã đơn theo từng xe, hoặc None nếu không tìm được lịch đi được.
        """
        cac_xe, cac_ma_don, bo_tinh = self._chuan_bi(cac_don, cac_moc_xe, bay_gio_giay)
        if not cac_ma_don:
            return self._ket_qua({xe: [] for xe in cac_xe}, bo_tinh)
        if not cac_xe:
            return None

        ngau_nhien = Random(self.hat_giong)
        so_don = len(cac_ma_don)
        so_diem_cat = len(cac_xe) - 1
        chi_phi_da_cham = {}

        def cham(ca_the):
            if ca_the not in chi_phi_da_cham:
                phuong_an = self._giai_ma(ca_the, cac_xe)
                chi_phi_da_cham[ca_the] = bo_tinh.cham(phuong_an)
            return chi_phi_da_cham[ca_the]

        # Cá thể gồm một hoán vị đơn và các điểm cắt lịch cho từng xe.
        cac_nhom = [cac_ma_don[i::len(cac_xe)] for i in range(len(cac_xe))]
        thu_tu_khoi_tao = tuple(ma for nhom in cac_nhom for ma in nhom)
        diem_cat_khoi_tao = []
        vi_tri_cat = 0
        for nhom in cac_nhom[:-1]:
            vi_tri_cat += len(nhom)
            diem_cat_khoi_tao.append(vi_tri_cat)
        quan_the = [(thu_tu_khoi_tao, tuple(diem_cat_khoi_tao))]
        for _ in range(self.so_ca_the - 1):
            thu_tu = tuple(ngau_nhien.sample(cac_ma_don, so_don))
            diem_cat = tuple(sorted(ngau_nhien.randrange(so_don + 1) for _ in range(so_diem_cat)))
            quan_the.append((thu_tu, diem_cat))

        for _ in range(self.so_the_he):
            quan_the.sort(key=cham)
            quan_the_moi = quan_the[:2]
            while len(quan_the_moi) < self.so_ca_the:
                cha = min(ngau_nhien.choices(quan_the, k=7), key=cham)
                me = min(ngau_nhien.choices(quan_the, k=7), key=cham)
                quan_the_moi.append(self._tao_con(cha, me, ngau_nhien))
            quan_the = quan_the_moi

        tot_nhat = min(quan_the, key=cham)
        return self._ket_qua(self._giai_ma(tot_nhat, cac_xe), bo_tinh)

    def _giai_ma(self, ca_the, cac_xe):
        thu_tu, diem_cat = ca_the
        phuong_an = {}
        dau = 0
        for ma_xe, cuoi in zip(cac_xe, diem_cat + (len(thu_tu),)):
            phuong_an[ma_xe] = list(thu_tu[dau:cuoi])
            dau = cuoi
        return phuong_an

    def _tao_con(self, cha, me, ngau_nhien):
        thu_tu = list(cha[0])
        if len(thu_tu) > 1 and ngau_nhien.random() < 0.90:
            # Lai OX: giữ một đoạn của cha rồi điền các đơn còn lại theo thứ tự của mẹ.
            dau, cuoi = sorted(ngau_nhien.sample(range(len(thu_tu)), 2))
            da_giu = set(thu_tu[dau:cuoi + 1])
            mau_me = me[0][cuoi + 1:] + me[0][:cuoi + 1]
            don_chua_dien = [don for don in mau_me if don not in da_giu]
            so_o_phia_sau = len(thu_tu) - cuoi - 1
            thu_tu[cuoi + 1:] = don_chua_dien[:so_o_phia_sau]
            thu_tu[:dau] = don_chua_dien[so_o_phia_sau:]

        if len(thu_tu) > 1 and ngau_nhien.random() < 0.30:
            i, j = ngau_nhien.sample(range(len(thu_tu)), 2)
            thu_tu[i], thu_tu[j] = thu_tu[j], thu_tu[i]

        diem_cat = list(ngau_nhien.choice((cha[1], me[1])))
        if diem_cat and ngau_nhien.random() < 0.30:
            i = ngau_nhien.randrange(len(diem_cat))
            diem_cat[i] = ngau_nhien.randrange(len(thu_tu) + 1)
            diem_cat.sort()

        return tuple(thu_tu), tuple(diem_cat)

    def _ket_qua(self, phuong_an, bo_tinh):
        thoi_gian, quang_duong = bo_tinh.cham(phuong_an)
        if not isfinite(thoi_gian):
            return None
        return {
            "phan_cong": phuong_an,
            "thoi_gian_cuoi_giay": thoi_gian,
            "tong_quang_duong_met": quang_duong,
        }
