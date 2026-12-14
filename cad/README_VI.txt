BAN VE 2D ROBOT ROKAE SR5-5/0.9C

Tệp chính: SR5_ba_hinh_chieu_mm.dxf (DXF R2010).
Mở trực tiếp bằng AutoCAD hoặc phần mềm hỗ trợ DXF.

- Hình chiếu đứng: mặt phẳng X-Z, nhìn từ -Y.
- Hình chiếu bằng: mặt phẳng X-Y, nhìn từ +Z.
- Hình chiếu cạnh: mặt phẳng Y-Z, nhìn từ +X.
- Góc khớp theo URDF: [0, 30, -60, 0, -90, 0] độ.
- Robot trần, gồm đế và 6 khâu; không gồm mỏ hàn hoặc camera.
- Modelspace dùng mm, hình học 1:1. Đo khoảng cách trong từng hình chiếu.
- Layout A2_1_5: khổ A2 ngang 594 x 420 mm, viewport tỷ lệ 1:5.
  Khi in từ layout này, chọn tỷ lệ giấy 1:1 và kiểm tra khổ giấy A2.
- Các hình chiếu được dịch chuyển riêng để bố trí trên khung; tọa độ trên
  bản vẽ không phải tọa độ tuyệt đối của điểm trong hệ đế robot.
- Mỗi khâu có layer xMateSR5_base/link1...link6; kích thước ở DIMENSIONS,
  ký hiệu tâm khớp ở JOINT_CENTERS, chữ ở TEXT, khung ở FRAME.
- Có thể dùng Zoom Extents nếu chưa thấy bản vẽ khi mở.

Nguồn: các STL visual trong external/rokae_ros2 và biến đổi khớp từ
sr5_v_welding_demo/generated/sr5_torch.urdf. Không dùng collision mesh.
Nguồn STL không có bản vẽ chế tạo hoặc lịch sử dựng hình CAD.

Các đường vector là đường bao và cạnh có góc gãy từ lưới tam giác;
kiểm tra che khuất dùng bộ đệm độ sâu bước 0,3 mm và dung sai số.
Bước này không phải độ chính xác hay dung sai chế tạo được chứng nhận.
Các nét nhỏ/đường gãy có thể còn xuất hiện do lưới STL và phép loại nét
khuất xấp xỉ. Các kích thước là kích thước bao của mesh tại tư thế đã chọn,
bao gồm phần nhô ra hoặc dây có trong mesh, không phải thông số tầm với.
Dùng để tham khảo hình dáng và bố trí lắp ráp, không dùng làm bản vẽ gia công.

SR5_DXF_kiem_tra.png: ảnh được render lại trực tiếp từ DXF đã ghi.
SR5_ba_hinh_chieu_xem_truoc.png: ảnh bố cục minh họa từ bộ xuất.
export_report.json: nguồn, SHA-256, kích thước bao và kết quả audit DXF.
export_dxf.py: mã tái tạo; dùng NumPy, SciPy, Numba, ezdxf, Matplotlib.

Ngày xuất: 05/12/2026.
