"""Chạy mô phỏng kho AMR."""

from argparse import ArgumentParser

from mo_phong.mo_phong_kho import MoPhongKho, cac_don_mau


def chay():
    doc_lenh = ArgumentParser(description=__doc__)
    doc_lenh.add_argument("--so-xe", type=int, choices=range(1, 5), default=4)
    doc_lenh.add_argument("--so-don", type=int, default=6)
    doc_lenh.add_argument("--xe-day", type=int, choices=range(5), default=0)
    doc_lenh.add_argument("--terminal", action="store_true", help="Chạy và in tiến độ trong terminal.")
    doc_lenh.add_argument("--hat-giong", type=int, default=7)
    doc_lenh.add_argument("--gioi-han-giay", type=int)
    tham_so = doc_lenh.parse_args()
    if tham_so.gioi_han_giay is not None and tham_so.gioi_han_giay <= 0:
        doc_lenh.error("--gioi-han-giay phải lớn hơn 0.")

    if not 1 <= tham_so.so_don <= 100:
        doc_lenh.error("--so-don phải từ 1 đến 100.")
    gioi_han = tham_so.gioi_han_giay or (700 if tham_so.terminal else float("inf"))

    def tao_mo_phong(so_xe_day, so_xe, so_don):
        mo_phong = MoPhongKho.doc_du_lieu(so_xe_day=so_xe_day, hat_giong=tham_so.hat_giong, so_xe=so_xe)
        for don in cac_don_mau(so_don):
            mo_phong.them_don(don)
        return mo_phong

    if not tham_so.terminal:
        from giao_dien import chay_giao_dien

        chay_giao_dien(tao_mo_phong, tham_so.xe_day, gioi_han, tham_so.so_xe, tham_so.so_don)
        return 0

    mo_phong = tao_mo_phong(tham_so.xe_day, tham_so.so_xe, tham_so.so_don)
    print(f"Bắt đầu với {len(mo_phong.cac_xe)} AMR và {len(mo_phong.cac_xe_day)} xe đẩy.", flush=True)
    so_don_truoc = 0
    while not mo_phong.da_xong and mo_phong.luc_giay < gioi_han:
        mo_phong.cap_nhat()
        if mo_phong.so_don_da_giao != so_don_truoc:
            so_don_truoc = mo_phong.so_don_da_giao
            print(f"{mo_phong.luc_giay:.1f} s | Đã giao {so_don_truoc}/{len(mo_phong.cac_don)} đơn.", flush=True)

    for don in mo_phong.cac_don.values():
        print(don.ma_don, don.ma_xe, don.trang_thai, don.luc_giao_xong_giay)
    print(f"{mo_phong.so_don_da_giao}/{len(mo_phong.cac_don)} đơn đã giao sau {mo_phong.luc_giay:.1f} giây mô phỏng.")
    if mo_phong.da_xong:
        print("Các xe đã về bãi.")
    else:
        print("Đã tới giới hạn thời gian mô phỏng.")
    return 0 if mo_phong.da_xong else 1


if __name__ == "__main__":
    raise SystemExit(chay())

