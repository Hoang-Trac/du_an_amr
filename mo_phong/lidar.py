"""LiDAR 2D mô phỏng bằng các tia phát từ tâm robot."""

from math import cos, inf, isfinite, pi, sin, sqrt


def _khoang_cach_toi_hop(vi_tri, huong, hop):
    """Tính khoảng cách tới hình chữ nhật theo hướng của tia."""
    do_dai_vao = 0.0
    do_dai_ra = inf

    for toa_do, thanh_phan, mep_duoi, mep_tren in zip(vi_tri, huong, hop[:2], hop[2:]):
        if abs(thanh_phan) < 1e-10:
            if not mep_duoi <= toa_do <= mep_tren:
                return inf
            continue

        den_mep_duoi = (mep_duoi - toa_do) / thanh_phan
        den_mep_tren = (mep_tren - toa_do) / thanh_phan
        do_dai_vao = max(do_dai_vao, min(den_mep_duoi, den_mep_tren))
        do_dai_ra = min(do_dai_ra, max(den_mep_duoi, den_mep_tren))
        if do_dai_vao > do_dai_ra:
            return inf
    return do_dai_vao


def _khoang_cach_toi_robot(vi_tri, huong, xe_khac):
    """Tính khoảng cách tới thân tròn của một robot khác."""
    x, y = vi_tri
    tam_x, tam_y = xe_khac.vi_tri_met
    dx, dy = tam_x - x, tam_y - y
    chieu = dx * huong[0] + dy * huong[1]
    khoang_ngang_binh_phuong = dx * dx + dy * dy - chieu * chieu
    do_lech = xe_khac.ban_kinh_met ** 2 - khoang_ngang_binh_phuong
    if do_lech < -1e-12:
        return inf

    nua_doan_cat = sqrt(max(0.0, do_lech))
    if chieu + nua_doan_cat < 0:
        return inf
    return max(0.0, chieu - nua_doan_cat)


class LidarMoPhong:
    def __init__(self, ban_do, tam_met=4.0, so_tia=36):
        if not isfinite(tam_met) or tam_met <= 0:
            raise ValueError("Tầm LiDAR phải là số mét hữu hạn, lớn hơn 0.")
        if not isinstance(so_tia, int) or so_tia <= 0:
            raise ValueError("Số tia LiDAR phải là số nguyên dương.")

        self.ban_do = ban_do
        self.tam_met = tam_met
        self.so_tia = so_tia
        self.cac_goc_rad = []
        for i in range(so_tia):
            goc = i * 2 * pi / so_tia
            if goc > pi:
                goc -= 2 * pi
            self.cac_goc_rad.append(goc)

    def quet(self, xe, cac_xe=(), cac_hop_bo_sung_met=()):
        """Trả về các tia tương đối với hướng xe, đo khoảng cách bằng mét."""
        vi_tri = xe.vi_tri_met
        cac_hop = list(self.ban_do.cac_hop_vat_can_met) + list(cac_hop_bo_sung_met)
        cac_xe_khac = [xe_khac for xe_khac in cac_xe if xe_khac.ma_xe != xe.ma_xe]
        cac_tia = []

        for goc_rad in self.cac_goc_rad:
            goc_tuyet_doi = xe.huong_rad + goc_rad
            huong = cos(goc_tuyet_doi), sin(goc_tuyet_doi)
            khoang_cach = self._khoang_cach_toi_bien(vi_tri, huong)
            for hop in cac_hop:
                khoang_cach = min(khoang_cach, _khoang_cach_toi_hop(vi_tri, huong, hop))
            for xe_khac in cac_xe_khac:
                khoang_cach = min(khoang_cach, _khoang_cach_toi_robot(vi_tri, huong, xe_khac))

            cac_tia.append({
                "goc_rad": goc_rad,
                "khoang_cach_met": min(khoang_cach, self.tam_met),
                "cham_vat_can": khoang_cach <= self.tam_met,
            })
        return cac_tia

    def _khoang_cach_toi_bien(self, vi_tri, huong):
        rong_met = self.ban_do.so_cot * self.ban_do.canh_o_met
        cao_met = self.ban_do.so_hang * self.ban_do.canh_o_met
        khoang_cach = inf
        for toa_do, thanh_phan, gioi_han in zip(vi_tri, huong, (rong_met, cao_met)):
            if thanh_phan > 1e-10:
                khoang_cach = min(khoang_cach, (gioi_han - toa_do) / thanh_phan)
            elif thanh_phan < -1e-10:
                khoang_cach = min(khoang_cach, -toa_do / thanh_phan)
        return max(0.0, khoang_cach)
