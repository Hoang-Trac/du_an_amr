from collections import deque
import unittest
from math import dist
from types import SimpleNamespace

from mo_phong.don_hang import DonHang
from mo_phong.mo_phong_kho import MoPhongKho


class TestChoTram(unittest.TestCase):
    def setUp(self):
        self.mp = MoPhongKho.doc_du_lieu(so_xe_day=0, hat_giong=7)

    def test_o_cho_quanh_tram_bo_o_theo_lan_va_loi_ra(self):
        ban_do = self.mp.ban_do
        kich_thuoc = ban_do.khu_giao_hang["kich_thuoc_vung_o"]

        for tram in ban_do.khu_giao_hang["cac_tram"]:
            x, y = tram["o_goc_giao"]
            rong, cao = kich_thuoc
            cac_o_ke = (
                {(cot, hang) for cot in range(x, x + rong) for hang in (y - 1, y + cao)}
                | {(cot, hang) for hang in range(y, y + cao) for cot in (x - 1, x + rong)}
            )
            cac_o_cho = ban_do.o_cho_theo_tram[tram["ma"]]

            self.assertTrue(cac_o_cho)
            self.assertLessEqual(cac_o_cho, cac_o_ke)
            for o in cac_o_cho:
                self.assertTrue(ban_do.o_di_duoc(o))
                self.assertNotEqual(ban_do.quy_tac_tai_o(o), "bam_phai")
                self.assertIn(o, ban_do._o_can_chua)
                self.assertIsNotNone(
                    self.mp.lap_tuyen.tim_duong(o, tuple(tram["o_goc_giao"]))
                )

    def test_robot_dang_den_o_cho_duoc_cap_tram_neu_tram_vua_trong(self):
        xe = self.mp.cac_xe["R1"]
        don = DonHang("TEST", "K1-B", "D3")
        xe.don_hang_hien_tai = don
        td = self.mp._tien_do[xe.ma_xe]
        td.giai_doan = "cho_tram"
        self.mp._giu_tram["D3"] = "R2"

        self.mp._cap_nhat_cong_viec(xe)

        self.assertEqual(td.giai_doan, "den_o_cho_tram")
        self.assertIn(td.o_cho_tram, self.mp.lap_tuyen.cac_o_cho_tram("D3"))
        self.assertEqual(self.mp._hang_cho_tram["D3"], ["R1"])
        self.assertEqual(self.mp._giu_o_cho_tram["D3"][td.o_cho_tram], "R1")

        xe.vi_tri_met = self.mp.ban_do.tam_o_sang_met(td.o_cho_tram)
        xe.chi_so_diem_bam = len(xe.tuyen_duong_met)
        td.cac_luot_qua.clear()
        self.mp._cap_nhat_cong_viec(xe)

        self.assertEqual(td.giai_doan, "cho_tram")
        self.assertTrue(td.da_vao_o_cho_tram)
        self.assertEqual(self.mp._giu_tram["D3"], "R2")

        self.mp._giu_tram.pop("D3")
        self.mp._cap_nhat_cong_viec(xe)

        self.assertEqual(td.giai_doan, "vao_tram")
        self.assertEqual(self.mp._giu_tram["D3"], "R1")
        self.assertEqual(self.mp._hang_cho_tram["D3"], [])
        self.assertEqual(xe.tuyen_duong_met[-1], self.mp.ban_do.tam_o_sang_met((2, 18)))

    def test_tram_trong_truoc_khi_xe_den_o_cho_thi_di_thang_vao_tram(self):
        xe = self.mp.cac_xe["R1"]
        xe.don_hang_hien_tai = DonHang("TEST", "K1-B", "D3")
        td = self.mp._tien_do[xe.ma_xe]
        td.giai_doan = "cho_tram"
        self.mp._giu_tram["D3"] = "R2"

        self.mp._cap_nhat_cong_viec(xe)
        o_cho = td.o_cho_tram
        self.assertIsNotNone(o_cho)
        self.assertFalse(td.da_vao_o_cho_tram)

        self.mp._giu_tram.pop("D3")
        self.mp._cap_nhat_cong_viec(xe)

        self.assertEqual(td.giai_doan, "vao_tram")
        self.assertIsNone(td.o_cho_tram)
        self.assertNotIn(o_cho, self.mp._giu_o_cho_tram["D3"])

    def test_hoan_vao_tram_den_khi_robot_da_ra_khoi_nut_dang_giu_quyen(self):
        xe = self.mp.cac_xe["R1"]
        don = DonHang("TEST", "K1-B", "D3")
        xe.don_hang_hien_tai = don
        td = self.mp._tien_do[xe.ma_xe]
        o_cho = (3, 17)
        td.o_cho_tram = o_cho
        td.da_vao_o_cho_tram = False
        self.mp._hang_cho_tram["D3"].append(xe.ma_xe)
        self.mp._giu_o_cho_tram["D3"][o_cho] = xe.ma_xe

        self.mp._dat_tuyen(xe, o_cho, "den_o_cho_tram", o_bat_dau=(12, 3))
        luot_ng3 = next(luot for luot in td.cac_luot_qua if luot.ma_nut == "NG3")
        td.cac_luot_qua = deque([luot_ng3])
        self.mp.quan_ly_nut._dang_giu_quyen[xe.ma_xe] = SimpleNamespace(luot=luot_ng3)
        tuyen_dang_di = tuple(xe.tuyen_duong_met)

        self.assertFalse(self.mp._cap_quyen_vao_tram(xe))
        self.assertEqual(td.giai_doan, "den_o_cho_tram")
        self.assertEqual(self.mp._hang_cho_tram["D3"], ["R1"])
        self.assertNotIn("D3", self.mp._giu_tram)
        self.assertEqual(self.mp._giu_o_cho_tram["D3"][o_cho], "R1")
        self.assertEqual(tuple(xe.tuyen_duong_met), tuyen_dang_di)

        self.mp.quan_ly_nut._dang_giu_quyen.pop(xe.ma_xe)
        xe.vi_tri_met = self.mp.ban_do.tam_o_sang_met((9, 9))
        self.assertFalse(self.mp._cap_quyen_vao_tram(xe))
        self.assertEqual(self.mp._hang_cho_tram["D3"], ["R1"])
        self.assertNotIn("D3", self.mp._giu_tram)
        self.assertEqual(self.mp._giu_o_cho_tram["D3"][o_cho], "R1")
        self.assertEqual(tuple(xe.tuyen_duong_met), tuyen_dang_di)

        xe.vi_tri_met = self.mp.ban_do.tam_o_sang_met((10, 9))
        self.assertTrue(self.mp._cap_quyen_vao_tram(xe))
        self.assertEqual(td.giai_doan, "vao_tram")
        self.assertEqual(self.mp._giu_tram["D3"], "R1")
        self.assertEqual(self.mp._hang_cho_tram["D3"], [])

    def test_robot_dung_tron_ven_trong_o_cho_truoc_khi_duoc_tinh_la_dang_cho(self):
        mp = MoPhongKho.doc_du_lieu(so_xe_day=0, hat_giong=7, so_xe=1)
        xe = mp.cac_xe["R1"]
        xe.don_hang_hien_tai = DonHang("TEST", "K1-B", "D3")
        mp._tien_do["R1"].giai_doan = "cho_tram"
        mp._giu_tram["D3"] = "R2"

        for _ in range(1200):
            mp.cap_nhat()
            if mp._tien_do["R1"].giai_doan == "cho_tram":
                break

        td = mp._tien_do["R1"]
        self.assertEqual(td.giai_doan, "cho_tram")
        self.assertTrue(td.da_vao_o_cho_tram)
        self.assertLessEqual(
            dist(xe.vi_tri_met, mp.ban_do.tam_o_sang_met(td.o_cho_tram)),
            0.02,
        )


if __name__ == "__main__":
    unittest.main()
