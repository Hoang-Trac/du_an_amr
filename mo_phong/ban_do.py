"""Bản đồ kho dùng chung cho mô phỏng, lập tuyến và hiển thị."""

import json
from math import ceil, floor, isfinite
from random import Random


class BanDoKho:
    def __init__(self, du_lieu, hat_giong=None):
        luoi = du_lieu["luoi"]
        self.so_cot = luoi["so_cot"]
        self.so_hang = luoi["so_hang"]
        self.canh_o_met = luoi["canh_o_met"]
        if self.so_cot <= 0 or self.so_hang <= 0:
            raise ValueError("Số cột và số hàng phải lớn hơn 0.")
        if not isfinite(self.canh_o_met) or self.canh_o_met <= 0:
            raise ValueError("Cạnh ô phải là số mét dương.")

        self.ke_hang = du_lieu["ke_hang"]
        self.khu_lay_hang = du_lieu["khu_lay_hang"]
        self.khu_giao_hang = du_lieu["khu_giao_hang"]
        self.bai_do = du_lieu["bai_do"]
        self.vat_can_co_dinh = du_lieu["vat_can_co_dinh"]
        self.vat_can_khoi_tao = du_lieu["vat_can_khoi_tao"]
        self.xe_day = du_lieu["xe_day"]
        self.giao_thong = du_lieu["giao_thong"]

        self._vung_chan_co_dinh = self.ke_hang + self.vat_can_co_dinh
        self._o_chan_co_dinh = set()
        for vung in self._vung_chan_co_dinh:
            self._o_chan_co_dinh.update(self._o_trong_vung(vung))

        self._o_khu_ke = self._o_trong_vung(self.giao_thong["khu_ke"])
        self._nut_theo_o = {}
        for nut in self.giao_thong["nut_giao"]:
            for o in self._o_trong_vung(nut):
                if o in self._nut_theo_o or o in self._o_chan_co_dinh:
                    raise ValueError(f'Nút {nut["ma"]} bị chắn hoặc đè lên nút khác.')
                self._nut_theo_o[o] = nut["ma"]

        self.o_cho_theo_tram = self._tao_o_cho_tram()
        self._o_can_chua = self._tao_o_can_chua()
        self.cac_vach_ngan_met = self._tao_vach_ngan()
        self.dat_vat_can_khoi_tao(hat_giong)

    @classmethod
    def doc_tu_json(cls, duong_dan, hat_giong=None):
        with open(duong_dan, encoding="utf-8-sig") as tep:
            du_lieu = json.load(tep)
        ban_do = cls(du_lieu, hat_giong)
        return ban_do

    def trong_ban_do(self, o):
        cot, hang = o
        return 0 <= cot < self.so_cot and 0 <= hang < self.so_hang

    def o_di_duoc(self, o):
        return self.trong_ban_do(o) and tuple(o) not in self.cac_o_bi_chan

    def o_duoc_dat_vat_can(self, o):
        return all(type(v) is int for v in o) and self.o_di_duoc(o) and tuple(o) not in self._o_can_chua

    def quy_tac_tai_o(self, o):
        if not self.trong_ban_do(o):
            return None
        if tuple(o) in self._o_khu_ke:
            return self.giao_thong["khu_ke"]["quy_tac"]
        return self.giao_thong["quy_tac_mac_dinh"]

    def nut_tai_o(self, o):
        return self._nut_theo_o.get(tuple(o))

    def tam_o_sang_met(self, tam_o):
        cot, hang = tam_o
        return (cot + 0.5) * self.canh_o_met, (hang + 0.5) * self.canh_o_met

    def dat_vat_can_khoi_tao(self, hat_giong=None):
        """Chọn chỗ cho từng món đồ tĩnh trong lượt mô phỏng mới."""
        ngau_nhien = Random(hat_giong)
        cac_o_bi_chan = self._o_chan_co_dinh.copy()
        vat_can_da_dat = []
        canh = self.vat_can_khoi_tao["canh_o"]
        if canh <= 0:
            raise ValueError("Cạnh vật cản phải lớn hơn 0.")

        for vat_can in self.vat_can_khoi_tao["cac_vat_can"]:
            cac_o_cam = cac_o_bi_chan | self._o_can_chua
            cac_o_goc_hop_le = set()
            for vung in vat_can["vung_ung_vien"]:
                cac_o_vung = self._o_trong_vung(vung)
                for cot, hang in cac_o_vung:
                    o_cuoi = (cot + canh - 1, hang + canh - 1)
                    if o_cuoi not in cac_o_vung:
                        continue
                    cac_o_vat_can = self._hinh_chu_nhat((cot, hang), canh, canh)
                    if cac_o_vat_can.isdisjoint(cac_o_cam):
                        cac_o_goc_hop_le.add((cot, hang))

            if not cac_o_goc_hop_le:
                raise ValueError(f'Không còn ô trống để đặt {vat_can["ma"]}.')
            o_goc = ngau_nhien.choice(sorted(cac_o_goc_hop_le))
            vat_can_da_dat.append({
                "ma": vat_can["ma"], "ten": vat_can["ten"],
                "o_goc": o_goc, "rong": canh, "cao": canh,
            })
            cac_o_bi_chan.update(self._hinh_chu_nhat(o_goc, canh, canh))

        self.vat_can_da_dat = vat_can_da_dat
        self.cac_o_bi_chan = cac_o_bi_chan
        self.cac_hop_vat_can_met = [
            self._hop_met(vung) for vung in self._vung_chan_co_dinh + vat_can_da_dat
        ] + self.cac_vach_ngan_met

    def _hinh_chu_nhat(self, o_goc, rong, cao):
        x, y = o_goc
        if rong <= 0 or cao <= 0:
            raise ValueError(f"Kích thước vùng tại {o_goc} phải dương.")
        if not self.trong_ban_do(o_goc) or not self.trong_ban_do((x + rong - 1, y + cao - 1)):
            raise ValueError(f"Vùng tại {o_goc} vượt ra ngoài bản đồ.")
        return {(cot, hang) for cot in range(x, x + rong) for hang in range(y, y + cao)}

    def _o_trong_vung(self, vung):
        return self._hinh_chu_nhat(vung["o_goc"], vung["rong"], vung["cao"])

    def _tao_o_can_chua(self):
        cac_o = set(self._nut_theo_o)
        for cot, hang in self._nut_theo_o:
            # Chừa các ô liền kề để không chắn cửa vào nút giao.
            for o in ((cot - 1, hang), (cot + 1, hang), (cot, hang - 1), (cot, hang + 1)):
                if self.trong_ban_do(o):
                    cac_o.add(o)

        nua_canh = self.khu_lay_hang["canh_o"] / 2
        for diem in self.khu_lay_hang["cac_diem"]:
            x, y = diem["tam_o"]
            # Điểm lấy đặt ở giữa hai tâm ô thì diện tích của nó chạm cả hai ô.
            x_dau = floor(x - nua_canh + 0.5)
            y_dau = floor(y - nua_canh + 0.5)
            rong = ceil(x + nua_canh + 0.5) - x_dau
            cao = ceil(y + nua_canh + 0.5) - y_dau
            cac_o.update(self._hinh_chu_nhat((x_dau, y_dau), rong, cao))

        rong, cao = self.khu_giao_hang["kich_thuoc_vung_o"]
        for tram in self.khu_giao_hang["cac_tram"]:
            for ten in ("o_goc_giao", "o_goc_ra", "o_goc_thoat"):
                cac_o.update(self._hinh_chu_nhat(tram[ten], rong, cao))
        for cac_o_cho in self.o_cho_theo_tram.values():
            cac_o.update(cac_o_cho)

        for cho in self.bai_do["cac_cho_do"]:
            cac_o.update(self._o_trong_vung(cho))
            for ten in ("o_vao", "o_ra"):
                o = tuple(cho[ten])
                if not self.trong_ban_do(o):
                    raise ValueError(f'{ten} của {cho["ma"]} nằm ngoài bản đồ.')
                cac_o.add(o)
        return cac_o

    def _tao_o_cho_tram(self):
        rong, cao = self.khu_giao_hang["kich_thuoc_vung_o"]
        cac_o_bao_ve = set()
        for tram in self.khu_giao_hang["cac_tram"]:
            for ten in ("o_goc_giao", "o_goc_ra", "o_goc_thoat"):
                cac_o_bao_ve.update(self._hinh_chu_nhat(tram[ten], rong, cao))

        o_cho_theo_tram = {}
        cac_o_cho_da_chon = set()
        for tram in self.khu_giao_hang["cac_tram"]:
            x, y = tram["o_goc_giao"]
            cac_o_ke = (
                {(cot, hang) for cot in range(x, x + rong) for hang in (y - 1, y + cao)}
                | {(cot, hang) for hang in range(y, y + cao) for cot in (x - 1, x + rong)}
            )
            cac_o_cho = {
                o for o in cac_o_ke
                if self.trong_ban_do(o)
                and o not in cac_o_bao_ve
                and o not in cac_o_cho_da_chon
                and o not in self._o_chan_co_dinh
                and o not in self._nut_theo_o
                and self.quy_tac_tai_o(o) != "bam_phai"
            }
            o_cho_theo_tram[tram["ma"]] = cac_o_cho
            cac_o_cho_da_chon.update(cac_o_cho)
        return o_cho_theo_tram

    def _hop_met(self, vung):
        x, y = vung["o_goc"]
        return tuple(v * self.canh_o_met for v in (x, y, x + vung["rong"], y + vung["cao"]))

    def _tao_vach_ngan(self):
        cho_theo_ma = {cho["ma"]: cho for cho in self.bai_do["cac_cho_do"]}
        nua_day = self.bai_do["be_day_vach_met"] / 2
        cac_vach = []
        for ma_a, ma_b in self.bai_do["cac_vach_ngan"]:
            ax0, ay0, ax1, ay1 = self._hop_met(cho_theo_ma[ma_a])
            bx0, by0, bx1, by1 = self._hop_met(cho_theo_ma[ma_b])
            trai, duoi = max(ax0, bx0), max(ay0, by0)
            phai, tren = min(ax1, bx1), min(ay1, by1)
            if trai == phai and duoi < tren:
                cac_vach.append((trai - nua_day, duoi, phai + nua_day, tren))
            elif duoi == tren and trai < phai:
                cac_vach.append((trai, duoi - nua_day, phai, tren + nua_day))
            else:
                raise ValueError(f"Hai chỗ đỗ {ma_a} và {ma_b} phải chung một cạnh.")
        return cac_vach
