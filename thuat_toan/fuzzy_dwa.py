"""Điều khiển từng xe theo điểm bám A* và tia LiDAR."""

from math import atan2, cos, dist, inf, isfinite, pi, sin, sqrt


def _gioi_han(gia_tri, thap, cao):
    return max(thap, min(cao, gia_tri))


def _tang_tuyen_tinh(x, dau, cuoi):
    return _gioi_han((x - dau) / (cuoi - dau), 0.0, 1.0)


def _lay_mau(thap, cao, so_mau):
    if cao - thap <= 1e-9:
        return [thap]
    cac_mau = [thap + (cao - thap) * i / (so_mau - 1) for i in range(so_mau)]
    if thap < 0 < cao and all(abs(mau) > 1e-9 for mau in cac_mau):
        cac_mau.append(0.0)
    return cac_mau


def _doan_tham_chieu(tuyen):
    cac_doan = []
    for (x, y), (u, v) in zip(tuyen, tuyen[1:]):
        dx, dy = u - x, v - y
        do_dai_binh_phuong = dx * dx + dy * dy
        if do_dai_binh_phuong > 0:
            cac_doan.append((x, y, dx, dy, 1.0 / do_dai_binh_phuong))
    return cac_doan


def _lech_tuyen_binh_phuong(x, y, cac_doan):
    nho_nhat = inf
    for ax, ay, dx, dy, nghich_dao in cac_doan:
        px, py = x - ax, y - ay
        ty_le = _gioi_han((px * dx + py * dy) * nghich_dao, 0.0, 1.0)
        lech_x, lech_y = px - ty_le * dx, py - ty_le * dy
        nho_nhat = min(nho_nhat, lech_x * lech_x + lech_y * lech_y)
    return nho_nhat


class FuzzyDWA:
    TOC_DO_TOI_DA_M_S = 0.85
    TANG_TOC_M_S2 = 0.85
    GIAM_TOC_M_S2 = 1.10
    TOC_DO_QUAY_TOI_DA_RAD_S = 1.8
    GIA_TOC_QUAY_RAD_S2 = 3.2
    BUOC_DU_DOAN_GIAY = 0.10
    SO_BUOC_DU_DOAN = 20
    NGUONG_DEN_DIEM_MET = 0.10
    NGUONG_DUNG_LIDAR_MET = 0.60
    BUOC_CHON_DIEM_NHAP_TUYEN_MET = 0.05

    def __init__(self):
        self._cac_diem_ne = {}
        self._so_nhip_thong_loi = {}

    def gioi_han_toc_do_fuzzy(self, khoang_truoc_met, toc_do_hien_tai_m_s):
        """Gộp các luật gần, vừa, xa và chậm, nhanh thành giới hạn tốc độ."""
        gan = 1 - _tang_tuyen_tinh(khoang_truoc_met, 0.50, 1.0)
        xa = _tang_tuyen_tinh(khoang_truoc_met, 1.0, 1.8)
        vua = 1 - gan - xa
        nhanh = _tang_tuyen_tinh(toc_do_hien_tai_m_s, 0.25, 0.65)
        cham = 1 - nhanh
        return (gan * (cham * 0.25 + nhanh * 0.14)
                + vua * (cham * 0.56 + nhanh * 0.40)
                + xa * self.TOC_DO_TOI_DA_M_S)

    def dieu_khien(self, xe, diem_bam_met, cac_tia, buoc_giay, *, tam_duoc_phep=None,
                  du_phong_lidar_met=0.005, bam_tuyen=False, tuyen_tham_chieu=(), goc_sap_toi=None, vao_bai=False):
        """Trả lệnh cho một nhịp. Điểm bám và tia LiDAR cùng dùng đơn vị mét.

        Mô phỏng có thể truyền tam_duoc_phep(vi_tri_met, luc_du_doan_giay) để
        giữ xe trước vạch và kiểm tra biên của bản đồ.
        tuyen_tham_chieu gồm các đầu đoạn DWA cần bám. goc_sap_toi gồm
        góc đổi hướng (rad) và khoảng cách dọc tới góc (m).
        """
        xe.cung_an_toan = []
        if not isfinite(buoc_giay) or buoc_giay <= 0:
            raise ValueError("Bước thời gian phải là số giây dương.")
        if diem_bam_met is None:
            self._cac_diem_ne.pop(xe.ma_xe, None)
            return self._lenh(0.0, 0.0, 0.0, inf, True)

        diem_can, khoang_truoc = self._du_lieu_lidar(xe, cac_tia)
        nguong = xe.ban_kinh_met + xe.khoang_ho_an_toan_met
        diem_tuyen = tuple(diem_bam_met)
        cac_doan = _doan_tham_chieu(tuyen_tham_chieu)
        moc_ne = diem_tuyen
        if cac_doan:
            _, _, dx, dy, nghich_dao = cac_doan[0]
            do_dai_nghich_dao = sqrt(nghich_dao)
            moc_ne = (tuyen_tham_chieu[1], round(dx * do_dai_nghich_dao, 8), round(dy * do_dai_nghich_dao, 8))
        diem_bam_met = self._diem_bam_cuc_bo(xe, diem_tuyen, diem_can, nguong, tam_duoc_phep, moc_ne)
        dang_ne = diem_bam_met != diem_tuyen
        if dang_ne:
            cac_doan = []
        toc_do_cu = xe.van_toc_tien_m_s
        gioi_han_fuzzy = self.gioi_han_toc_do_fuzzy(khoang_truoc, toc_do_cu)
        khoang_den_diem = dist(xe.vi_tri_met, diem_bam_met)

        v_thap = max(0.0, toc_do_cu - self.GIAM_TOC_M_S2 * buoc_giay)
        gioi_han_khi_den = sqrt(2 * self.GIAM_TOC_M_S2 * max(0.0, khoang_den_diem - 0.05))
        if bam_tuyen:
            # Tính quãng hãm sớm trước điểm dừng hoặc góc rẽ.
            toc_ham = 0.70
            tre = toc_ham * buoc_giay
            khoang_ham = max(0.0, khoang_den_diem - 0.07)
            gioi_han_khi_den = sqrt(tre * tre + 2 * toc_ham * khoang_ham) - tre
            if goc_sap_toi is not None and not dang_ne:
                goc_rad, khoang_den_goc = goc_sap_toi
                do_gat = min(goc_rad / (pi / 2), 1.0)
                toc_tai_goc = 0.85 - 0.62 * do_gat
                khoang_ham_goc = max(0.0, khoang_den_goc - 0.32 * do_gat)
                gioi_han_goc = sqrt(tre * tre + toc_tai_goc ** 2 + 2 * toc_ham * khoang_ham_goc) - tre
                gioi_han_khi_den = min(gioi_han_khi_den, gioi_han_goc)

        if cac_doan:
            x0, y0, dx, dy, nghich_dao = cac_doan[0]
            x, y = xe.vi_tri_met
            ty_le = sqrt(nghich_dao)
            lech_ngang = ((y - y0) * dx - (x - x0) * dy) * ty_le
            khoang_con = ((x0 + dx - x) * dx + (y0 + dy - y) * dy) * ty_le
            if abs(lech_ngang) <= 0.25 and khoang_con >= 1.05:
                # Giảm tốc theo độ lệch giữa đầu xe và hướng tới điểm bám.
                goc_toi_diem_bam = atan2(diem_bam_met[1] - y, diem_bam_met[0] - x)
                cos_lech_huong = max(0.0, cos(goc_toi_diem_bam - xe.huong_rad))
                toc_do_theo_huong = self.TOC_DO_TOI_DA_M_S * cos_lech_huong ** 2
                gioi_han_khi_den = min(gioi_han_khi_den, toc_do_theo_huong)

            # Khi vao doan cuoi, giam toc de canh huong ve dung tam dich.
            if vao_bai and khoang_den_diem < 1.65 and not dang_ne:
                goc_dich = atan2(diem_bam_met[1] - y, diem_bam_met[0] - x)
                dung_huong = max(0.0, cos(goc_dich - xe.huong_rad))
                gioi_han_khi_den = min(gioi_han_khi_den, khoang_den_diem * 0.85 * dung_huong ** 4)

        v_cao = max(v_thap, min(toc_do_cu + self.TANG_TOC_M_S2 * buoc_giay,
                               gioi_han_fuzzy, gioi_han_khi_den))
        can_gan = self._vat_can_sat_huong_di(xe, diem_bam_met, diem_can, nguong)
        if can_gan:
            v_thap = 0.0
        buoc_quay = self.GIA_TOC_QUAY_RAD_S2 * buoc_giay
        w_thap = max(-self.TOC_DO_QUAY_TOI_DA_RAD_S, xe.van_toc_quay_rad_s - buoc_quay)
        w_cao = min(self.TOC_DO_QUAY_TOI_DA_RAD_S, xe.van_toc_quay_rad_s + buoc_quay)
        w_dung = _gioi_han(0.0, w_thap, w_cao)
        if khoang_den_diem <= self.NGUONG_DEN_DIEM_MET and v_thap == 0:
            return self._lenh(0.0, w_dung, gioi_han_fuzzy, khoang_truoc, True, diem_bam_met)

        diem_tot = -inf
        v_tot, w_tot = 0.0, w_dung
        cac_moc = [self.BUOC_DU_DOAN_GIAY * i for i in range(1, self.SO_BUOC_DU_DOAN + 1)]
        if not any(abs(moc - buoc_giay) < 1e-9 for moc in cac_moc):
            cac_moc.append(buoc_giay)
            cac_moc.sort()

        x, y = xe.vi_tri_met
        goc_toi_diem_bam = atan2(diem_bam_met[1] - y, diem_bam_met[0] - x) - xe.huong_rad
        lech_huong = atan2(sin(goc_toi_diem_bam), cos(goc_toi_diem_bam))
        w_bam = self._toc_quay_bam_thang(xe, cac_doan, goc_sap_toi, khoang_den_diem, khoang_truoc)
        cac_mau_quay = _lay_mau(w_thap, w_cao, 9)
        if w_bam is not None:
            w_bam = _gioi_han(w_bam, w_thap, w_cao)
            if all(abs(w_bam - mau) > 1e-9 for mau in cac_mau_quay):
                cac_mau_quay.append(w_bam)
        for v in _lay_mau(v_thap, v_cao, 5):
            for w in cac_mau_quay:
                if v > 0 and can_gan:
                    diem_sau, _ = xe.du_doan_chuyen_dong(v, w, buoc_giay)
                    if any(dist(diem_sau, diem) < khoang - 1e-9 for diem, khoang in can_gan):
                        continue
                diem = self._cham_quy_dao(
                    xe, diem_bam_met, diem_can, nguong + du_phong_lidar_met, v, w,
                    khoang_den_diem, cac_moc, tam_duoc_phep, cac_doan,
                )
                if abs(lech_huong) < pi / 2:
                    # Chấm góc quay tích lũy để cung vòng dài không được lợi khi góc gập qua pi.
                    lech_cuoi = abs(lech_huong - w * cac_moc[-1])
                    diem -= 0.85 * max(0.0, lech_cuoi - pi / 2)
                if w_bam is not None:
                    diem -= 5.0 * (w - w_bam) ** 2
                if isfinite(diem):
                    xe.cung_an_toan.append((diem, v, w))
                if diem > diem_tot:
                    diem_tot = diem
                    v_tot, w_tot = v, w

        # Nếu không có cung an toàn, dừng tiến ngay thay vì đi theo cung đã bị loại.
        return self._lenh(v_tot, w_tot, gioi_han_fuzzy, khoang_truoc, isfinite(diem_tot), diem_bam_met)

    def _toc_quay_bam_thang(self, xe, cac_doan, goc_sap_toi, khoang_den_diem, khoang_truoc):
        if (not cac_doan or khoang_den_diem < 0.55 or khoang_truoc < 0.85
                or (goc_sap_toi is not None and goc_sap_toi[1] < 0.90)):
            return None

        x0, y0, dx, dy, nghich_dao = cac_doan[0]
        x, y = xe.vi_tri_met
        lech_ngang = ((y - y0) * dx - (x - x0) * dy) * sqrt(nghich_dao)
        goc = atan2(dy, dx) - xe.huong_rad
        lech_huong = atan2(sin(goc), cos(goc))
        if abs(lech_ngang) > 0.30 or abs(lech_huong) > 0.45:
            return None
        if abs(lech_ngang) < 0.012 and abs(lech_huong) < 0.012:
            return 0.0

        # Lấy hướng của đoạn thẳng làm mốc và chỉnh dần theo độ lệch ngang.
        goc_sua = lech_huong - atan2(lech_ngang, 1.20)
        return _gioi_han(2.5 * goc_sua, -0.32, 0.32)

    def _diem_bam_cuc_bo(self, xe, dich, diem_can, nguong, tam_duoc_phep, moc_ne):
        """Khi tuyến phía trước bị chắn, chọn một điểm tạm ở bên hông."""
        vi_tri = xe.vi_tri_met
        diem_ne_cu = self._cac_diem_ne.get(xe.ma_xe)
        if diem_ne_cu is None or diem_ne_cu[0] != moc_ne:
            self._so_nhip_thong_loi.pop(xe.ma_xe, None)
        if diem_ne_cu is not None:
            moc_cu, diem_ne = diem_ne_cu
            if moc_cu == moc_ne and len(moc_ne) == 3:
                cuoi, dx, dy = moc_ne
                x, y = vi_tri
                doc_dich = (dich[0] - x) * dx + (dich[1] - y) * dy
                doc_ne = (diem_ne[0] - x) * dx + (diem_ne[1] - y) * dy
                if doc_dich > 0 and self._doan_duong_trong(
                    vi_tri, dich, diem_can, nguong + 0.03, tam_duoc_phep
                ):
                    so_nhip = self._so_nhip_thong_loi.get(xe.ma_xe, 0) + 1
                    self._so_nhip_thong_loi[xe.ma_xe] = so_nhip
                    if so_nhip >= 3:
                        self._cac_diem_ne.pop(xe.ma_xe)
                        self._so_nhip_thong_loi.pop(xe.ma_xe)
                        return dich
                else:
                    self._so_nhip_thong_loi.pop(xe.ma_xe, None)
                if doc_ne <= 0.10:
                    con_lai = (cuoi[0] - diem_ne[0]) * dx + (cuoi[1] - diem_ne[1]) * dy
                    buoc = min(0.50 - doc_ne, con_lai)
                    tiep = (diem_ne[0] + buoc * dx, diem_ne[1] + buoc * dy)
                    if buoc > 0 and self._doan_duong_trong(vi_tri, tiep, diem_can, nguong, tam_duoc_phep):
                        self._cac_diem_ne[xe.ma_xe] = (moc_ne, tiep)
                        return tiep
                    if doc_ne < 0:
                        self._cac_diem_ne.pop(xe.ma_xe, None)
                        diem_ne_cu = None
            if (diem_ne_cu is not None and moc_cu == moc_ne and dist(vi_tri, diem_ne) > self.NGUONG_DEN_DIEM_MET
                    and self._doan_duong_trong(vi_tri, diem_ne, diem_can, nguong, tam_duoc_phep)):
                return diem_ne
            self._cac_diem_ne.pop(xe.ma_xe, None)
            self._so_nhip_thong_loi.pop(xe.ma_xe, None)

        if len(moc_ne) == 3:
            cuoi = moc_ne[0]
            dx, dy = moc_ne[1:]
            x, y = xe.vi_tri_met
            doc_con = (cuoi[0] - x) * dx + (cuoi[1] - y) * dy
            lech_phai = (x - cuoi[0]) * dy - (y - cuoi[1]) * dx
            # Nhập lại tuyến gần xe khi nối thẳng tới điểm nhìn trước cắt mép vật cản.
            if (tam_duoc_phep is not None and doc_con > 0.20
                    and abs(lech_phai) > self.NGUONG_DEN_DIEM_MET
                    and not self._doan_duong_trong((x, y), dich, (), nguong, tam_duoc_phep)):
                doc_dich = (dich[0] - x) * dx + (dich[1] - y) * dy
                gioi_han = max(0.0, min(doc_dich, doc_con))
                buoc_chon = self.BUOC_CHON_DIEM_NHAP_TUYEN_MET
                so_buoc = int(gioi_han / buoc_chon)
                for i in range(so_buoc, -1, -1):
                    tien = i * buoc_chon
                    muc = (x - lech_phai * dy + tien * dx, y + lech_phai * dx + tien * dy)
                    if self._doan_duong_trong((x, y), muc, diem_can, nguong, tam_duoc_phep):
                        return muc
            if doc_con > 0.8 and any(
                -0.25 < (u-x)*dx + (v-y)*dy < min(2.2, doc_con)
                and abs((u-cuoi[0])*dy - (v-cuoi[1])*dx) < nguong - 0.02
                for u, v in diem_can
            ):
                lech = nguong + 0.06 - lech_phai
                muc = (x + 0.65*dx + lech*dy, y + 0.65*dy - lech*dx)
                if self._doan_duong_trong((x,y), muc, diem_can, nguong, tam_duoc_phep):
                    self._cac_diem_ne[xe.ma_xe] = (moc_ne, muc)
                    return muc

        khoang_dich = dist(vi_tri, dich)
        if khoang_dich <= self.NGUONG_DEN_DIEM_MET:
            return dich
        x, y = vi_tri
        dx, dy = (dich[0] - x) / khoang_dich, (dich[1] - y) / khoang_dich
        if (tam_duoc_phep is not None and xe.van_toc_tien_m_s < 1e-8
                and abs(xe.van_toc_quay_rad_s) < 1e-8):
            # Khi dừng sát vách, tìm điểm bám ngắn ở khoảng trống bên cạnh.
            do_dai = min(0.80, khoang_dich)
            diem_truoc = (x + do_dai * dx, y + do_dai * dy)
            if not self._doan_duong_trong(vi_tri, diem_truoc, (), nguong, tam_duoc_phep):
                for lech in (0.22, 0.40):
                    for ben in (1, -1):
                        tien = min(0.12, khoang_dich / 3)
                        diem_ne = (x + tien * dx - ben * lech * dy, y + tien * dy + ben * lech * dx)
                        if self._doan_duong_trong(vi_tri, diem_ne, diem_can, nguong, tam_duoc_phep):
                            self._cac_diem_ne[xe.ma_xe] = (moc_ne, diem_ne)
                            return diem_ne
        if khoang_dich < 1.10:
            return dich

        vat_can_truoc = []
        for can_x, can_y in diem_can:
            ngang = (can_y - y) * dx - (can_x - x) * dy
            doc = (can_x - x) * dx + (can_y - y) * dy
            if abs(ngang) < nguong and 0 < doc <= min(1.8, khoang_dich):
                vat_can_truoc.append(doc)
        if not vat_can_truoc:
            return dich

        tien = max(0.0, min(vat_can_truoc) - nguong - 0.15)
        lech = nguong + 0.55
        for ben in (1, -1):
            diem_ne = (x + tien * dx - ben * lech * dy, y + tien * dy + ben * lech * dx)
            if self._doan_duong_trong(vi_tri, diem_ne, diem_can, nguong + 0.015, tam_duoc_phep):
                self._cac_diem_ne[xe.ma_xe] = (moc_ne, diem_ne)
                return diem_ne
        return dich

    def _doan_duong_trong(self, dau, dich, diem_can, nguong, tam_duoc_phep):
        # Thử đoạn dẫn đến điểm né, sau đó DWA vẫn kiểm tra từng cung chuyển động.
        do_dai = dist(dau, dich)
        so_mau = max(1, int(do_dai / 0.05))
        for i in range(1, so_mau + 1):
            diem = tuple(a + (b - a) * i / so_mau for a, b in zip(dau, dich))
            if tam_duoc_phep is not None and not tam_duoc_phep(diem, do_dai * i / (so_mau * 0.40)):
                return False
            if any(dist(diem, can) < nguong for can in diem_can):
                return False
        return True

    def _vat_can_sat_huong_di(self, xe, dich, diem_can, nguong):
        x, y = xe.vi_tri_met
        dx, dy = dich[0] - x, dich[1] - y
        dai = dist(xe.vi_tri_met, dich)
        if dai <= self.NGUONG_DEN_DIEM_MET:
            return ()
        dx, dy = dx / dai, dy / dai
        cac_diem_gan = []
        for u, v in diem_can:
            px, py = u - x, v - y
            khoang = dist((x, y), (u, v))
            if khoang >= self.NGUONG_DUNG_LIDAR_MET:
                continue
            if px * cos(xe.huong_rad) + py * sin(xe.huong_rad) < khoang * cos(pi / 6):
                continue
            doc = _gioi_han(px * dx + py * dy, 0.0, dai)
            if dist((px, py), (dx * doc, dy * doc)) < nguong:
                cac_diem_gan.append(((u, v), khoang))
        return cac_diem_gan

    def _du_lieu_lidar(self, xe, cac_tia):
        x, y = xe.vi_tri_met
        diem_can = []
        khoang_truoc = inf
        for tia in cac_tia:
            if not tia["cham_vat_can"]:
                continue
            goc_tia = tia["goc_rad"]
            khoang_cach = tia["khoang_cach_met"]
            if abs(goc_tia) <= pi / 6:
                khoang_truoc = min(khoang_truoc, khoang_cach)
            goc = xe.huong_rad + goc_tia
            diem_can.append((x + khoang_cach * cos(goc), y + khoang_cach * sin(goc)))
        return diem_can, khoang_truoc

    def _cham_quy_dao(self, xe, dich, diem_can, nguong, v, w, khoang_dau, cac_moc, tam_duoc_phep, cac_doan=()):
        binh_phuong_khoang_ho = 1.25 ** 2
        nguong_binh_phuong = nguong ** 2
        tong_lech_binh_phuong = 0.0
        for luc in cac_moc:
            vi_tri, huong = xe.du_doan_chuyen_dong(v, w, luc)
            if tam_duoc_phep is not None and not tam_duoc_phep(vi_tri, luc):
                return -inf
            x, y = vi_tri
            for can_x, can_y in diem_can:
                dx, dy = x - can_x, y - can_y
                binh_phuong = dx * dx + dy * dy
                if binh_phuong < nguong_binh_phuong:
                    return -inf
                binh_phuong_khoang_ho = min(binh_phuong_khoang_ho, binh_phuong)
            if cac_doan:
                tong_lech_binh_phuong += _lech_tuyen_binh_phuong(x, y, cac_doan)

        dx, dy = dich[0] - x, dich[1] - y
        khoang_cuoi = dist(vi_tri, dich)
        tien_do = khoang_dau - khoang_cuoi
        bam_huong = 1.0 if khoang_cuoi <= self.NGUONG_DEN_DIEM_MET else cos(atan2(dy, dx) - huong)
        phat_lech_tuyen = 1.5 * tong_lech_binh_phuong / len(cac_moc)
        return (3.0 * tien_do + 0.85 * bam_huong + 0.45 * sqrt(binh_phuong_khoang_ho)
                + 0.12 * v - 0.03 * abs(w) - phat_lech_tuyen)

    def _lenh(self, v, w, gioi_han_fuzzy, khoang_truoc, co_quy_dao, diem_nham_met=None):
        return {
            "van_toc_tien_m_s": v,
            "van_toc_quay_rad_s": w,
            "gioi_han_fuzzy_m_s": gioi_han_fuzzy,
            "khoang_truoc_met": khoang_truoc,
            "diem_nham_met": diem_nham_met,
            "co_quy_dao": co_quy_dao,
        }

