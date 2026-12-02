import unittest
from types import SimpleNamespace

from thuat_toan.quan_ly_doi_xe import LuotQuaNut, QuanLyNutGiao


class BanDoThuNho:
    canh_o_met = 0.75
    giao_thong = {
        "nut_giao": [
            {"ma": "NG1", "o_goc": (3, 1), "rong": 1, "cao": 1},
        ],
    }

    @staticmethod
    def o_di_duoc(o):
        return True


class TestChoTruocNutGiao(unittest.TestCase):
    def setUp(self):
        self.bo_dieu_phoi = QuanLyNutGiao(BanDoThuNho(), SimpleNamespace())
        self.luot = LuotQuaNut(
            "NG1",
            1,
            2,
            (4, 1),
            ((1.875, 1.125), (2.625, 1.125), (3.375, 1.125)),
            (1, 0),
            (1, 0),
        )

    def test_requests_permission_while_waiting_one_cell_before_entry(self):
        accepted = self.bo_dieu_phoi.xin_quyen(
            "R1",
            self.luot,
            (1.125, 1.125),
            0.0,
        )

        self.assertTrue(accepted)
        self.assertEqual(self.bo_dieu_phoi.diem_cho("R1"), self.luot.diem_cho_met)

    def test_rejects_request_beyond_current_waiting_range(self):
        accepted = self.bo_dieu_phoi.xin_quyen(
            "R1",
            self.luot,
            (0.675, 1.125),
            0.0,
        )

        self.assertFalse(accepted)
        self.assertIsNone(self.bo_dieu_phoi.diem_cho("R1"))
