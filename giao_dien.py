"""Cửa sổ mô phỏng kho AMR."""

import tkinter as tk
from math import atan2, cos, floor, sin
from time import perf_counter
from tkinter import ttk

from mo_phong.don_hang import DonHang
from mo_phong.lich_su import LichSuMoPhong


NEN = "#edf2f8"
TRANG = "#ffffff"
CHU = "#162945"
CHU_PHU = "#536b86"
VIEN = "#d3deec"
MAU_XE = ("#225add", "#00867d", "#a74710", "#7947c8")
TRANG_THAI_DON = {
    "cho_phan_nhiem": "Chờ phân",
    "da_phan_cong": "Đã phân",
    "di_lay_hang": "Đi lấy",
    "di_giao_hang": "Đi giao",
    "da_giao": "Đã giao",
}


class GiaoDienKho:
    def __init__(self, cua_so, tao_mo_phong, so_xe_day, gioi_han_giay, so_xe=4, so_don=6):
        self.cua_so = cua_so
        self._tao_mo_phong = tao_mo_phong
        self.gioi_han_giay = gioi_han_giay
        self.mo_phong = tao_mo_phong(so_xe_day, so_xe, so_don)
        self._lich_su = LichSuMoPhong(self.mo_phong)
        self.mau_theo_xe = {f"R{i}": mau for i, mau in enumerate(MAU_XE, 1)}
        self._vi_tri_xe_truoc = {}
        self._hop_xe_day_truoc = {}
        self._luc_ve = 0.0
        self._giay_ve = 0.1
        self.dang_chay = False
        self._hen = None
        self._ty_le = 1.0
        self._goc = (0.0, 0.0)
        self._hang_don_da_ve = {}

        self.so_xe = tk.StringVar(value=str(so_xe))
        self._so_don_ban_dau = so_don
        self.so_don = tk.StringVar(value=str(so_don))
        self.so_xe_day = tk.StringVar(value=str(so_xe_day))
        self.toc_do = tk.StringVar(value="2×")
        self.xe_lidar = tk.StringVar(value="R1")
        self.dat_vat_can = tk.BooleanVar(value=False)
        self.thong_tin_o = tk.StringVar(value="Gốc (0, 0) ở dưới trái · Ô 0,75 m · Hở an toàn 0,10 m")
        self.hien_lidar = tk.BooleanVar(value=False)
        self.thong_ke = tk.StringVar()
        self.trang_thai = tk.StringVar()
        self.ten_nut = tk.StringVar(value="Tạm dừng")
        self.thoi_gian = tk.DoubleVar(value=0.0)
        self.nhan_thoi_gian = tk.StringVar(value="0.0 / 0.0 s")
        self._tao_bo_cuc()
        self._cap_nhat_thong_tin()
        cua_so.bind("<Destroy>", self._dong_lich_su, add="+")
        cua_so.after(16, self._ve_khung)

    def _tao_bo_cuc(self):
        cua_so = self.cua_so
        cua_so.title("Mô phỏng kho AMR")
        rong = min(1380, cua_so.winfo_screenwidth() - 40)
        cao = min(860, cua_so.winfo_screenheight() - 105)
        cua_so.geometry(f"{rong}x{cao}")
        cua_so.minsize(min(820, rong), min(510, cao))
        cua_so.configure(bg=NEN)

        kieu = ttk.Style(cua_so)
        kieu.theme_use("clam")
        kieu.configure("TButton", padding=(10, 6), font=("Segoe UI", 10))
        kieu.configure("Chay.TButton", background="#225add", foreground=TRANG)
        kieu.map("Chay.TButton", background=[("active", "#1946b3")])
        kieu.configure("Treeview", background=TRANG, fieldbackground=TRANG, foreground=CHU,
                      rowheight=25, borderwidth=0, font=("Segoe UI", 9))
        kieu.configure("Treeview.Heading", background="#eef4fa", foreground=CHU, font=("Segoe UI", 9, "bold"))

        tieu_de = tk.Frame(cua_so, bg="#142946", padx=18, pady=13)
        tieu_de.pack(fill="x")
        tk.Label(tieu_de, text="Mô phỏng kho AMR", bg="#142946", fg=TRANG,
                 font=("Segoe UI", 19, "bold")).pack(side="left")
        tk.Label(tieu_de, textvariable=self.thong_ke, bg="#142946", fg=TRANG,
                 font=("Segoe UI", 15, "bold")).pack(side="right")

        thanh = tk.Frame(cua_so, bg=TRANG, padx=16, pady=8)
        thanh.pack(fill="x")
        ttk.Button(thanh, textvariable=self.ten_nut, command=self._doi_trang_thai,
                   style="Chay.TButton").pack(side="left")
        ttk.Button(thanh, text="Chạy lại", command=self._chay_lai).pack(side="left", padx=(7, 16))
        tk.Label(thanh, text="Số xe", bg=TRANG, fg=CHU).pack(side="left", padx=(0, 4))
        chon_xe = ttk.Combobox(thanh, textvariable=self.so_xe, values=(1, 2, 3, 4),
                               width=3, state="readonly")
        chon_xe.pack(side="left", padx=(0, 12))
        chon_xe.bind("<<ComboboxSelected>>", self._chay_lai)
        tk.Label(thanh, text="Số đơn", bg=TRANG, fg=CHU).pack(side="left", padx=(0, 4))
        so_don = ttk.Spinbox(thanh, textvariable=self.so_don, from_=1, to=100, width=4, command=self._chay_lai)
        so_don.pack(side="left", padx=(0, 12))
        so_don.bind("<Return>", self._chay_lai)
        ttk.Button(thanh, text="Thêm đơn", command=self._mo_them_don).pack(side="left", padx=(0, 16))
        tk.Label(thanh, text="Tốc độ", bg=TRANG, fg=CHU).pack(side="left", padx=(0, 4))
        ttk.Combobox(thanh, textvariable=self.toc_do, values=("0.5×", "1×", "2×", "4×", "8×"),
                     width=4, state="readonly").pack(side="left", padx=(0, 14))
        tk.Label(thanh, text="Xe đẩy", bg=TRANG, fg=CHU).pack(side="left", padx=(0, 4))
        toi_da = self.mo_phong.ban_do.xe_day["so_xe_toi_da"]
        chon_xe_day = ttk.Combobox(thanh, textvariable=self.so_xe_day, values=tuple(range(toi_da + 1)),
                                  width=3, state="readonly")
        chon_xe_day.pack(side="left", padx=(0, 14))
        chon_xe_day.bind("<<ComboboxSelected>>", self._chay_lai)
        tk.Label(thanh, textvariable=self.trang_thai, bg=TRANG, fg=CHU_PHU).pack(side="right")

        tuy_chon = tk.Frame(cua_so, bg="#e4edf7", padx=16, pady=3)
        tuy_chon.pack(fill="x")
        tk.Checkbutton(tuy_chon, text="Đặt / bỏ vật cản tĩnh", variable=self.dat_vat_can,
                       command=self._doi_che_do_dat_vat_can, bg="#e4edf7", fg=CHU).pack(side="left")
        tk.Checkbutton(tuy_chon, text="LiDAR", variable=self.hien_lidar, command=self._ve_dong,
                       bg="#e4edf7", fg=CHU).pack(side="left")
        self._chon_lidar = ttk.Combobox(tuy_chon, textvariable=self.xe_lidar,
                                       values=tuple(self.mo_phong.cac_xe), width=4, state="readonly")
        self._chon_lidar.pack(side="left")
        self._chon_lidar.bind("<<ComboboxSelected>>", lambda _: self._ve_dong())

        thoi_gian = tk.Frame(cua_so, bg=TRANG, padx=16, pady=4)
        thoi_gian.pack(fill="x")
        tk.Label(thoi_gian, text="Xem lại", bg=TRANG, fg=CHU).pack(side="left", padx=(0, 10))
        self._thanh_thoi_gian = tk.Scale(
            thoi_gian, from_=0, to=0, resolution=0.1, orient="horizontal",
            variable=self.thoi_gian, command=self._keo_thoi_gian,
            showvalue=False, bg=TRANG, highlightthickness=0)
        self._thanh_thoi_gian.pack(side="left", fill="x", expand=True)
        self._thanh_thoi_gian.bind("<ButtonPress-1>", self._dung_de_tua)
        tk.Label(thoi_gian, textvariable=self.nhan_thoi_gian, bg=TRANG,
                 fg=CHU_PHU, width=20, anchor="e").pack(side="right")

        than = tk.Frame(cua_so, bg=NEN, padx=12, pady=12)
        than.pack(fill="both", expand=True)
        than.columnconfigure(0, weight=1)
        than.rowconfigure(0, weight=1)
        vung_ban_do = tk.Frame(than, bg=TRANG, highlightthickness=1, highlightbackground=VIEN)
        vung_ban_do.grid(row=0, column=0, sticky="nsew")
        ban_do = self.mo_phong.ban_do
        chieu_rong = ban_do.so_cot * ban_do.canh_o_met
        chieu_cao = ban_do.so_hang * ban_do.canh_o_met
        tk.Label(vung_ban_do,
                 text=f"Bản đồ kho   {ban_do.so_cot} × {ban_do.so_hang} ô   ·   {chieu_rong:g} × {chieu_cao:g} m",
                 font=("Segoe UI", 11, "bold"), bg=TRANG, fg=CHU, padx=12, pady=7).pack(anchor="w")
        self.ban_ve = tk.Canvas(vung_ban_do, bg=TRANG, highlightthickness=0)
        self.ban_ve.pack(fill="both", expand=True)
        self.ban_ve.bind("<Configure>", self._ve_lai_ban_do)
        self.ban_ve.bind("<Button-1>", self._bam_ban_do)
        self.ban_ve.bind("<Motion>", self._re_ban_do)
        tk.Label(vung_ban_do, textvariable=self.thong_tin_o, bg=TRANG, fg=CHU_PHU,
                 anchor="w", padx=12, pady=4).pack(fill="x")

        ben = tk.Frame(than, bg=TRANG, highlightthickness=1, highlightbackground=VIEN, padx=10, pady=8)
        ben.grid(row=0, column=1, sticky="nsew", padx=(10, 0))
        tk.Label(ben, text="Đội xe", bg=TRANG, fg=CHU, font=("Segoe UI", 11, "bold")).pack(anchor="w")
        self._the_xe = {}
        for ma, mau in self.mau_theo_xe.items():
            the = tk.Frame(ben, bg="#f3f7fc", padx=7, pady=4)
            the.pack(fill="x", pady=(5, 0))
            tk.Label(the, text=ma, width=3, anchor="w", bg="#f3f7fc", fg=mau,
                     font=("Segoe UI", 10, "bold")).pack(side="left")
            thong_tin = tk.StringVar()
            tk.Label(the, textvariable=thong_tin, anchor="w", bg="#f3f7fc", fg=CHU,
                     font=("Segoe UI", 9), width=22).pack(side="left")
            self._the_xe[ma] = thong_tin

        self._hien_thi_tram = tk.StringVar()
        tk.Label(ben, text="Trạm giao", bg=TRANG, fg=CHU,
                 font=("Segoe UI", 10, "bold")).pack(anchor="w", pady=(8, 0))
        tk.Label(ben, textvariable=self._hien_thi_tram, bg="#f3f7fc", fg=CHU,
                 anchor="w", justify="left", padx=6, pady=4).pack(fill="x", pady=(4, 0))
        tk.Label(ben, text="Đơn hàng", bg=TRANG, fg=CHU,
                 font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(10, 4))
        vung_don = tk.Frame(ben, bg=TRANG)
        vung_don.pack(fill="both", expand=True)
        self._bang_don = ttk.Treeview(vung_don, columns=("don", "tuyen", "xe", "trang_thai"),
                                      show="headings", height=6, selectmode="none")
        for ma, ten, rong in (("don", "Đơn", 43), ("tuyen", "Tuyến", 82),
                              ("xe", "Xe", 30), ("trang_thai", "Trạng thái", 73)):
            self._bang_don.heading(ma, text=ten)
            self._bang_don.column(ma, width=rong, minwidth=rong, stretch=False, anchor="center")
        self._bang_don.tag_configure("da_giao", foreground="#08704f")
        thanh_cuon = ttk.Scrollbar(vung_don, orient="vertical", command=self._bang_don.yview)
        thanh_cuon.pack(side="right", fill="y")
        self._bang_don.configure(yscrollcommand=thanh_cuon.set)
        self._bang_don.pack(side="left", fill="both", expand=True)

    def _dong_lich_su(self, su_kien):
        if su_kien.widget is self.cua_so:
            self._lich_su.dong()

    def _dung_de_tua(self, su_kien=None):
        self.dang_chay = False
        if self._hen is not None:
            self.cua_so.after_cancel(self._hen)
            self._hen = None
        self._cap_nhat_thong_tin()
        self._ve_dong()

    def _keo_thoi_gian(self, gia_tri):
        giay = float(gia_tri)
        if abs(giay - self.mo_phong.luc_giay) < self.mo_phong.BUOC_GIAY / 2:
            return
        self._dung_de_tua()
        self.mo_phong = self._lich_su.tua(giay)
        self._vi_tri_xe_truoc.clear()
        self._hop_xe_day_truoc.clear()
        self._cap_nhat_thong_tin()
        self._ve_dong()

    def _doi_trang_thai(self):
        if self.mo_phong.da_xong or self.mo_phong.luc_giay >= self.gioi_han_giay:
            self._chay_lai()
            return
        if self.mo_phong.luc_giay == 0 and self.so_don.get() != str(self._so_don_ban_dau):
            self._chay_lai()
            if self.so_don.get() != str(self._so_don_ban_dau):
                return
        self.dang_chay = not self.dang_chay
        if self.dang_chay:
            self.dat_vat_can.set(False)
            self.ban_ve.configure(cursor="")
            self._hen = self.cua_so.after(0, self._chay_nhip)
        elif self._hen is not None:
            self.cua_so.after_cancel(self._hen)
            self._hen = None
        self._cap_nhat_thong_tin()

    def _chay_lai(self, su_kien=None):
        try:
            so_don = int(self.so_don.get())
        except ValueError:
            so_don = 0
        if not 1 <= so_don <= 100:
            self.thong_tin_o.set("Số đơn phải từ 1 đến 100.")
            return
        if self._hen is not None:
            self.cua_so.after_cancel(self._hen)
        mp = self._tao_mo_phong(int(self.so_xe_day.get()), int(self.so_xe.get()), so_don)
        for hop in self.mo_phong.cac_hop_them_met:
            canh = mp.ban_do.canh_o_met
            o = round(hop[0] / canh), round(hop[1] / canh)
            try:
                mp.doi_vat_can_tinh(o)
            except ValueError:
                continue
        self._so_don_ban_dau = so_don
        self.so_don.set(str(so_don))
        self.mo_phong = mp
        self._lich_su.dong()
        self._lich_su = LichSuMoPhong(mp)
        self._vi_tri_xe_truoc.clear()
        self._hop_xe_day_truoc.clear()
        self._bang_don.delete(*self._bang_don.get_children())
        self._hang_don_da_ve.clear()
        self._chon_lidar.configure(values=tuple(mp.cac_xe))
        if self.xe_lidar.get() not in mp.cac_xe:
            self.xe_lidar.set("R1")
        self.dat_vat_can.set(False)
        self.ban_ve.configure(cursor="")
        self.dang_chay = False
        self._ve_lai_ban_do()
        self._cap_nhat_thong_tin()
        self._hen = None

    def _chay_nhip(self):
        self._hen = None
        if not self.dang_chay:
            return
        dau = perf_counter()
        self._vi_tri_xe_truoc = {ma: (xe.vi_tri_met, xe.huong_rad)
                                for ma, xe in self.mo_phong.cac_xe.items()}
        self._hop_xe_day_truoc = {xd.ma: xd.hop() for xd in self.mo_phong.cac_xe_day}
        self.mo_phong = self._lich_su.tien(self.mo_phong)
        self._luc_ve = perf_counter()
        self._cap_nhat_thong_tin()
        if self.mo_phong.da_xong or self.mo_phong.luc_giay >= self.gioi_han_giay:
            self.dang_chay = False
        else:
            ms = self.mo_phong.BUOC_GIAY * 1000 / float(self.toc_do.get()[:-1])
            cho = max(2, round(ms - (perf_counter() - dau) * 1000))
            self._giay_ve = max(0.016, cho / 1000)
            self._hen = self.cua_so.after(cho, self._chay_nhip)
        if not self.dang_chay:
            self._ve_dong()

    def _ve_khung(self):
        if self.dang_chay:
            self._ve_dong()
        self.cua_so.after(16, self._ve_khung)

    def _o_tu_chuot(self, su_kien):
        x0, y0 = self._goc
        kich_thuoc_o = self._ty_le * self.mo_phong.ban_do.canh_o_met
        return floor((su_kien.x - x0) / kich_thuoc_o), floor((y0 - su_kien.y) / kich_thuoc_o)

    def _doi_che_do_dat_vat_can(self):
        if self.dat_vat_can.get():
            if self.dang_chay:
                self._doi_trang_thai()
            self.ban_ve.configure(cursor="crosshair")
            self.thong_tin_o.set("Bấm ô trống để đặt vật cản. Bấm lại để bỏ.")
        else:
            self.ban_ve.configure(cursor="")

    def _bam_ban_do(self, su_kien):
        if not self.dat_vat_can.get():
            return
        o = self._o_tu_chuot(su_kien)
        try:
            da_dat = self.mo_phong.doi_vat_can_tinh(o)
        except ValueError as loi:
            self.thong_tin_o.set(str(loi))
            return
        self._lich_su.ghi(self.mo_phong)
        self.thong_tin_o.set(f"{'Đã đặt' if da_dat else 'Đã bỏ'} vật cản ở ô {o}.")
        self._cap_nhat_thong_tin()
        self._ve_dong()

    def _re_ban_do(self, su_kien):
        if not self.dat_vat_can.get():
            o = self._o_tu_chuot(su_kien)
            if self.mo_phong.ban_do.trong_ban_do(o):
                self.thong_tin_o.set(f"Ô {o}  ·  Cạnh ô 0,75 m  ·  Hở an toàn 0,10 m")

    def _mo_them_don(self):
        cua_so = tk.Toplevel(self.cua_so)
        cua_so.title("Thêm đơn hàng")
        cua_so.transient(self.cua_so)
        cua_so.resizable(False, False)
        khung = ttk.Frame(cua_so, padding=14)
        khung.pack(fill="both", expand=True)
        b = self.mo_phong.ban_do
        cac_diem = tuple(d["ma"] for d in b.khu_lay_hang["cac_diem"])
        cac_tram = tuple(t["ma"] for t in b.khu_giao_hang["cac_tram"])
        diem = tk.StringVar(cua_so, value=cac_diem[0])
        tram = tk.StringVar(cua_so, value=cac_tram[0])
        for i, (ten, gia_tri, cac_gia_tri) in enumerate(
                (("Điểm lấy", diem, cac_diem), ("Trạm giao", tram, cac_tram))):
            ttk.Label(khung, text=ten).grid(row=i, column=0, sticky="w", padx=(0, 10), pady=5)
            ttk.Combobox(khung, textvariable=gia_tri, values=cac_gia_tri, width=15,
                         state="readonly").grid(row=i, column=1, pady=5)

        def them():
            self._them_don(diem.get(), tram.get())
            cua_so.destroy()

        ttk.Button(khung, text="Thêm đơn", command=them).grid(row=2, column=1, sticky="e", pady=(7, 0))
        cua_so.grab_set()

    def _them_don(self, diem, tram):
        mp = self.mo_phong
        i = len(mp.cac_don) + 1
        while f"DH{i}" in mp.cac_don:
            i += 1
        don = DonHang(f"DH{i}", diem, tram, mp.luc_giay)
        mp.them_don(don)
        self._lich_su.ghi(mp)
        self.thong_tin_o.set(f"Đã thêm {don.ma_don} · {diem} → {tram}.")
        self._cap_nhat_thong_tin()

    def _cap_nhat_thong_tin(self):
        mp = self.mo_phong
        self._thanh_thoi_gian.configure(to=self._lich_su.luc_cuoi)
        self.thoi_gian.set(mp.luc_giay)
        self.nhan_thoi_gian.set(f"{mp.luc_giay:.1f} / {self._lich_su.luc_cuoi:.1f} s")
        self.thong_ke.set(f"Đã giao {mp.so_don_da_giao} / {len(mp.cac_don)} đơn    ·    {mp.luc_giay:.1f} s")
        if mp.da_xong:
            tinh_trang, nut = "Các xe đã về bãi", "Chạy lại"
        elif mp.luc_giay >= self.gioi_han_giay:
            tinh_trang, nut = "Hết thời gian mô phỏng", "Chạy lại"
        elif self.dang_chay:
            tinh_trang, nut = "Đang chạy", "Tạm dừng"
        elif mp.luc_giay == 0:
            tinh_trang, nut = "Sẵn sàng", "Bắt đầu"
        else:
            tinh_trang, nut = "Đã tạm dừng", "Tiếp tục"
        so_con = len(mp.cac_don) - mp.so_don_da_giao
        if 0 < so_con <= 3:
            cac_ma_con = [don.ma_don for don in mp.cac_don.values() if don.luc_giao_xong_giay is None]
            tinh_trang += " · Còn " + ", ".join(cac_ma_con)
        self.trang_thai.set(tinh_trang)
        self.ten_nut.set(nut)
        for ma in self._the_xe.keys() - mp.cac_xe.keys():
            self._the_xe[ma].set("Tắt")
        trang_thai_tram = [f"{t['ma']} {mp.xe_giu_tram(t['ma']) or 'Trống'}"
                           for t in mp.ban_do.khu_giao_hang["cac_tram"]]
        self._hien_thi_tram.set("\n".join("   ·   ".join(trang_thai_tram[i:i + 3])
                                           for i in range(0, len(trang_thai_tram), 3)))
        for ma, xe in mp.cac_xe.items():
            don = xe.don_hang_hien_tai
            td = mp._tien_do[ma]
            if td.cho_nhuong_o:
                trang_thai_xe = "Nhường vị trí chờ"
            elif td.giai_doan == "cho_diem_lay":
                trang_thai_xe = "Chờ quyền vào lấy"
            elif mp.quan_ly_nut.diem_cho(ma) is not None:
                trang_thai_xe = "Chờ qua nút"
            elif td.diem_bat_dau_lui is not None:
                trang_thai_xe = "Lùi tránh"
            elif td.cho_loi_thong:
                trang_thai_xe = "Chờ lối thông"
            elif td.giai_doan == "roi_tram":
                trang_thai_xe = "Rời trạm"
            elif td.giai_doan == "den_o_cho_tram":
                trang_thai_xe = "Đến ô chờ trạm"
            elif td.giai_doan == "cho_tram":
                trang_thai_xe = "Chờ trạm giao"
            elif td.giai_doan == "lay":
                trang_thai_xe = "Đang lấy hàng"
            elif td.giai_doan == "giao":
                trang_thai_xe = "Đang giao hàng"
            elif td.giai_doan == "den_cho_lay":
                trang_thai_xe = "Đến điểm chờ lấy"
            elif don is not None:
                trang_thai_xe = {
                    "di_lay_hang": "Đi lấy",
                    "di_giao_hang": "Đi giao",
                    "roi_tram": "Rời trạm",
                }[xe.trang_thai]
            elif mp._tien_do[ma].giai_doan == "canh_huong_do":
                trang_thai_xe = "Căn hướng đỗ"
            elif xe.chi_so_diem_bam < len(xe.tuyen_duong_met):
                trang_thai_xe = "Về bãi"
            else:
                trang_thai_xe = "Chờ đơn"
            ma_don = f" · {don.ma_don}" if don is not None else ""
            self._the_xe[ma].set(f"{trang_thai_xe}{ma_don}   {xe.van_toc_tien_m_s:.2f} m/s")

        for ma in self._hang_don_da_ve.keys() - mp.cac_don.keys():
            self._bang_don.delete(ma)
            del self._hang_don_da_ve[ma]
        for ma, don in mp.cac_don.items():
            trang_thai_don = TRANG_THAI_DON[don.trang_thai] if don.luc_tao_giay <= mp.luc_giay else "Chưa tạo"
            hang = (ma, f"{don.ma_diem_lay} → {don.ma_tram_giao}", don.ma_xe or "—", trang_thai_don)
            if self._hang_don_da_ve.get(ma) != hang:
                if self._bang_don.exists(ma):
                    self._bang_don.item(ma, values=hang, tags=(don.trang_thai,))
                else:
                    self._bang_don.insert("", "end", iid=ma, values=hang, tags=(don.trang_thai,))
                self._hang_don_da_ve[ma] = hang

    def _pixel(self, x, y):
        x0, y0 = self._goc
        return x0 + x * self._ty_le, y0 - y * self._ty_le

    def _ve_hop(self, hop, mau, vien, the, nhan=None, mau_chu=CHU, co_chu=10):
        trai, duoi, phai, tren = hop
        x1, y1 = self._pixel(trai, tren)
        x2, y2 = self._pixel(phai, duoi)
        self.ban_ve.create_rectangle(x1, y1, x2, y2, fill=mau, outline=vien, tags=the)
        if nhan:
            self.ban_ve.create_text((x1 + x2) / 2, (y1 + y2) / 2, text=nhan,
                                    fill=mau_chu, font=("Segoe UI", co_chu, "bold"), tags=the)

    def _ve_lai_ban_do(self, su_kien=None):
        ve = self.ban_ve
        b = self.mo_phong.ban_do
        o = b.canh_o_met
        rong, cao = b.so_cot * o, b.so_hang * o
        w, h = ve.winfo_width(), ve.winfo_height()
        if w < 60 or h < 60:
            return
        self._ty_le = min((w - 44) / rong, (h - 42) / cao)
        self._goc = ((w - rong * self._ty_le) / 2, (h + cao * self._ty_le) / 2)
        ve.delete("all")

        def hop_o(vung):
            x, y = vung["o_goc"]
            return x * o, y * o, (x + vung["rong"]) * o, (y + vung["cao"]) * o

        self._ve_hop((0, 0, rong, cao), "#f4f8fc", "#9aabc0", "map")
        self._ve_hop(hop_o(b.giao_thong["khu_ke"]), "#e7f3f1", "#a9d2cb", "map")
        for cot in range(b.so_cot + 1):
            x, y = self._pixel(cot * o, 0)
            _, tren = self._pixel(0, cao)
            ve.create_line(x, y, x, tren, fill=VIEN, tags="map")
            ve.create_text(x + o * self._ty_le / 2, tren - 9, text=cot if cot < b.so_cot else "",
                           fill=CHU_PHU, font=("Segoe UI", 7), tags="map")
        for hang in range(b.so_hang + 1):
            x, y = self._pixel(0, hang * o)
            phai, _ = self._pixel(rong, 0)
            ve.create_line(x, y, phai, y, fill=VIEN, tags="map")
            ve.create_text(x - 12, y - o * self._ty_le / 2, text=hang if hang < b.so_hang else "",
                           fill=CHU_PHU, font=("Segoe UI", 7), tags="map")

        for nut in b.giao_thong["nut_giao"]:
            self._ve_hop(hop_o(nut), "#dce9ff", "#9bb8e8", "map", nut["ma"], "#385888", 8)
        for cac_o_cho in b.o_cho_theo_tram.values():
            for cot, hang in cac_o_cho:
                self._ve_hop((cot * o, hang * o, (cot + 1) * o, (hang + 1) * o),
                             "#e8f4ec", "#b8d5c1", "map")
        for ke in b.ke_hang:
            self._ve_hop(hop_o(ke), "#afbed0", "#8fa1b7", "map", ke["ma"])
        for vat_can in b.vat_can_co_dinh + b.vat_can_da_dat:
            nhan = vat_can["ma"] if vat_can["rong"] + vat_can["cao"] >= 5 else None
            self._ve_hop(hop_o(vat_can), "#9d765e", "#765543", "map", nhan, TRANG, 8)
        for diem in b.khu_lay_hang["cac_diem"]:
            x, y = b.tam_o_sang_met(diem["tam_o"])
            nua = o * 0.44
            self._ve_hop((x - nua, y - nua, x + nua, y + nua), "#dbf4e5", "#70ad90",
                         "map", diem["ma"], "#165547", 7)
        rw, rh = b.khu_giao_hang["kich_thuoc_vung_o"]
        for tram in b.khu_giao_hang["cac_tram"]:
            vung = {"o_goc": tram["o_goc_giao"], "rong": rw, "cao": rh}
            self._ve_hop(hop_o(vung), "#fff1ce", "#d7a444", "map", tram["ma"], "#7a4b07")
        for cho in b.bai_do["cac_cho_do"]:
            self._ve_hop(hop_o(cho), "#e3edff", "#a0b9e1", "map", cho["ma"], CHU_PHU, 8)
        for vach in b.cac_vach_ngan_met:
            self._ve_hop(vach, "#7990ab", "#7990ab", "map")
        self._ve_dong()

    def _ve_dong(self):
        ve = self.ban_ve
        mp = self.mo_phong
        ve.delete("dong")
        if ve.winfo_width() < 60 or ve.winfo_height() < 60:
            return
        ti_le = min(1.0, (perf_counter() - self._luc_ve) / self._giay_ve) if self.dang_chay else 1.0
        for ma, xe in mp.cac_xe.items():
            cac_diem = xe.tuyen_duong_met[xe.chi_so_diem_bam:]
            if cac_diem:
                toa_do = [p for diem in (xe.vi_tri_met, *cac_diem) for p in self._pixel(*diem)]
                ve.create_line(*toa_do, fill=self.mau_theo_xe[ma], dash=(5, 4), width=2, tags="dong")
            if self.hien_lidar.get() and ma == self.xe_lidar.get():
                x, y = xe.vi_tri_met
                for tia in mp.cac_tia_theo_xe.get(ma, ()):
                    goc = xe.huong_rad + tia["goc_rad"]
                    r = tia["khoang_cach_met"]
                    ve.create_line(*self._pixel(x, y), *self._pixel(x + r * cos(goc), y + r * sin(goc)),
                                   fill="#82a6d8", stipple="gray50", tags="dong")

        for hop in mp.cac_hop_them_met:
            self._ve_hop(hop, "#9d765e", "#765543", "dong")
        for xe_day in mp.cac_xe_day:
            moi = xe_day.hop()
            cu = self._hop_xe_day_truoc.get(xe_day.ma, moi)
            hop = tuple(a + (b - a) * ti_le for a, b in zip(cu, moi))
            self._ve_hop(hop, "#e88028", "#99500e", "dong", xe_day.ma, TRANG, 7)
        for ma, xe in mp.cac_xe.items():
            vi_tri, huong_cu = self._vi_tri_xe_truoc.get(ma, (xe.vi_tri_met, xe.huong_rad))
            vi_tri_hien = tuple(a + (b - a) * ti_le for a, b in zip(vi_tri, xe.vi_tri_met))
            doi_huong = xe.huong_rad - huong_cu
            huong = huong_cu + atan2(sin(doi_huong), cos(doi_huong)) * ti_le
            cx, cy = self._pixel(*vi_tri_hien)
            if xe.diem_nham_met is not None:
                tx, ty = self._pixel(*xe.diem_nham_met)
                mau = self.mau_theo_xe[ma]
                ve.create_line(cx, cy, tx, ty, fill=mau, width=1, tags="dong")
                ve.create_oval(tx - 4, ty - 4, tx + 4, ty + 4, fill=TRANG, outline=mau, width=2, tags="dong")
            r = xe.ban_kinh_met * self._ty_le
            ve.create_oval(cx - r, cy - r, cx + r, cy + r, fill=self.mau_theo_xe[ma],
                           outline=TRANG, width=1, tags="dong")
            ve.create_line(cx, cy, cx + (r + 4) * cos(huong), cy - (r + 4) * sin(huong),
                           fill=self.mau_theo_xe[ma], width=2, tags="dong")
            ve.create_text(cx, cy, text=ma[-1], fill=TRANG, font=("Segoe UI", 7, "bold"), tags="dong")
            if xe.dang_mang_hang:
                ve.create_rectangle(cx + r - 2, cy - r, cx + r + 3, cy - r + 5,
                                    fill="#ffd26b", outline="#9a641a", tags="dong")


def chay_giao_dien(tao_mo_phong, so_xe_day, gioi_han_giay, so_xe, so_don):
    cua_so = tk.Tk()
    GiaoDienKho(cua_so, tao_mo_phong, so_xe_day, gioi_han_giay, so_xe, so_don)
    cua_so.mainloop()

