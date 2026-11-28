# Bảng tín hiệu và trạng thái

Các chỉ số dưới đây dùng quy ước MATLAB, bắt đầu từ 1. Đơn vị chuẩn: m, s, kg, rad, N, N.m. Mọi vector số dùng `double`, kích thước cố định.

## Tín hiệu cấp cao

| Tín hiệu | Kích thước | Nội dung |
|---|---:|---|
| `ref` | 8x1 | Vị trí đặt leader (1:3), vận tốc đặt (4:6), yaw đặt (7), đạo hàm yaw đặt (8) |
| `X` | 36x1 | Ba nhóm 12 trạng thái vật lý |
| `C` | 96x1 | Ba nhóm 32 trạng thái điều khiển |
| `U` | 12x1 | Ba nhóm 4 đầu vào (4), (54) |
| `Xdot` | 36x1 | Đạo hàm của X, đầu vào Integrator Physical_states |
| `Cdot` | 96x1 | Đạo hàm của C, đầu vào Integrator Controller_states |
| `logC` | 132x1 | Ba nhóm 44 tín hiệu kiểm tra điều khiển |
| `logP` | 45x1 | Ba nhóm 15 tín hiệu kiểm tra Plant |

`P` là nhóm tham số cấu trúc, không phải dây tín hiệu. `P.m0` nghĩa là lấy trường `m0` trong nhóm `P`. Các khối đọc `P` từ Workspace khi cập nhật mô hình; nó không phải thông tin lấy từ bài báo bằng một thao tác tự động.

## X: mỗi UAV 12 phần tử

Cộng thêm `12*(i-1)` vào chỉ số dưới đây, với i=1 leader, i=2 F1, i=3 F2.

| Chỉ số trong nhóm | Biến | Ý nghĩa |
|---|---|---|
| 1:3 | p | [x;y;z] trong hệ đất |
| 4:6 | v | [x_dot;y_dot;z_dot] trong hệ đất |
| 7:9 | eta | [phi;theta;psi] |
| 10:12 | q | [phi_dot;theta_dot;psi_dot]; gọi q trong mã cho ngắn, không phải riêng pitch rate và không phải body rate chính xác |

## C: mỗi UAV 32 phần tử

Cộng thêm `32*(i-1)` vào chỉ số dưới đây.

| Chỉ số | Biến | Đạo hàm được ghi vào Cdot |
|---|---|---|
| 1:3 | Ip | Sai số vị trí ep, có giữ tích phân khi chạm giới hạn |
| 4:6 | Iv | Sai số vận tốc ev, có giữ giới hạn |
| 7:9 | Ia | Sai số sin góc roll/pitch và sai số yaw, có giữ giới hạn |
| 10:12 | Iw | Sai số vận tốc góc ew, có giữ giới hạn |
| 13:15 | vf | `(vstar-vf)/tauV` |
| 16:17 | sf | `(sinTarget-sf)/tauS` |
| 18:20 | wf | `(wstarLimited-wf)/tauW` |
| 21:26 | observerState | Trạng thái thứ nhất của 6 bộ quan sát, ước lượng [ev;ew] |
| 27:32 | disturbanceEstimate | Trạng thái thứ hai, ước lượng [delta_x;delta_y;delta_z;delta_phi;delta_theta;delta_psi] |

Trong điều khiển, các trạng thái tích phân được giới hạn trước khi nhân gain. Khi tích phân đã chạm giới hạn và sai số còn đẩy ra ngoài, đạo hàm tích phân bằng 0; khi sai số đổi chiều, tích phân được phép đi ngược lại. Đây là phần bổ sung của bản dựng. Bước số hữu hạn có thể làm trạng thái vượt rất nhỏ, nên mã còn chặn giá trị được sử dụng.

`Ip_dot=ep` được đưa vào Integrator nên đầu ra là `Ip(t)=Ip(0)+integral(ep dt)`. Nhân với `Kip` chỉ thay đổi mức tác động của thành phần tích phân; không tạo ra một phép tích phân mới.

## U: mỗi UAV 4 phần tử

Cộng thêm `4*(i-1)`.

| Chỉ số | Biến | Đơn vị và cách vào Plant |
|---|---|---|
| 1 | U1 | N, lực nâng tổng |
| 2 | U2 | N, mômen roll thực = `P.arm*U2` |
| 3 | U3 | N, mômen pitch thực = `P.arm*U3` |
| 4 | U4 | N.m, mômen yaw thực = U4 |

Việc gọi cả U2 và U3 là mômen trong phần văn bản bài báo không nhất quán với hệ số l trong (4). Mã tuân theo chính phương trình (4), tránh nhân chiều dài cánh tay đòn hai lần.

## logC: mỗi UAV 44 phần tử

Cộng thêm `44*(i-1)`.

| Chỉ số | Nội dung |
|---|---|
| 1:3 | ep: leader là p-pd trong hệ đất; follower là L-Ld trong hệ được chọn |
| 4:6 | ev=v-vf |
| 7:9 | ea=[sin(phi)-sf1;sin(theta)-sf2;wrap(psi-psi_d)] |
| 10:12 | ew=q-wf |
| 13:15 | vf, vận tốc đặt sau lọc |
| 16:17 | sf, sin góc đặt sau lọc |
| 18:20 | wf, vận tốc góc đặt sau lọc |
| 21:26 | Ước lượng nhiễu thực sự dùng bù; bằng 0 khi tắt HOSM |
| 27:29 | Vị trí mong muốn trong hệ đất |
| 30:32 | vstar sau giới hạn tốc độ, trước lọc |
| 33:34 | sinTarget sau giới hạn góc, trước lọc |
| 35:38 | U1,U2,U3,U4 sau giới hạn |
| 39 | Cờ chạm giới hạn lực nâng |
| 40 | Cờ chạm giới hạn mômen |
| 41 | Cờ chạm giới hạn sin góc đặt |
| 42 | Cờ chạm giới hạn vận tốc góc đặt |
| 43 | Cờ chạm giới hạn vận tốc tịnh tiến đặt |
| 44 | Cờ dùng bảo vệ mẫu số cos; nếu bật thì cần xem lại miền làm việc |

Cờ chỉ có 0 hoặc 1. Tỷ lệ cờ bật được tính theo các mẫu log; không phải chứng minh ổn định hay tỷ lệ một đại lượng vật lý nào khác.

## logP: mỗi UAV 15 phần tử

Cộng thêm `15*(i-1)`.

| Chỉ số | Nội dung |
|---|---|
| 1:3 | Delta tịnh tiến thật = gia tốc thật - gia tốc danh định, m/s^2 |
| 4:6 | Delta góc thật = gia tốc góc thật - gia tốc góc danh định, rad/s^2 |
| 7:9 | Lực khí động trong hệ đất, N |
| 10:12 | Mômen khí động trong hệ thân, N.m |
| 13:15 | Vận tốc gió trong hệ đất, m/s |

`logP` chỉ nối tới subsystem Logs. Nó không phải đầu vào của Controller.

## Dữ liệu sau Run

Subsystem Logs lưu sáu timeseries vào `out`: `uav_X`, `uav_C`, `uav_ref`, `uav_U`, `uav_logC`, `uav_logP`.

Ví dụ xem trực tiếp sai số x của follower 1:

```matlab
signal = out.uav_logC;
t = signal.Time;
data = squeeze(signal.Data);
exFollower1 = data(:,45); % 44 phan tu cua Leader + cot 1 cua F1
plot(t,exFollower1); grid on
xlabel('Thoi gian (s)'); ylabel('e_x follower 1 (m)');
```
