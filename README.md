# AGV_ROBOT

Tai lieu nay mo ta luong chay, cac module, mo hinh dieu khien, thong so hieu chinh va cac che do test cua firmware AGV.

> **Pham vi:** tai lieu duoc viet theo source hien co trong repository. Gia tri trong `robot_config.h` va `line_sensor.h` la cau hinh dang co; nhieu thong so co ghi chu can do lai tren robot that.

## 1. Tong quan

Robot la xe AGV hai banh vi sai, dung STM32F103xB va STM32 HAL. Firmware dang co cac chuc nang:

- Doc 5 mat line bang ADC1 scan + DMA.
- Doc encoder rieng cho banh trai va banh phai.
- Bam line bang phan hoi trang thai theo Lyapunov va bo quan sat Luenberger.
- Dieu khien toc do tung banh bang feed-forward theo model dong co ket hop PI.
- Doc cam bien mau TCS34725, phat hien co hang va phan loai do/xanh.
- Chay cac doan duong, giam toc, re nhanh theo mau va dung tai cuoi line.
- In telemetry va ket qua test qua UART.

Che do mac dinh trong `Core/Src/main.c` la `APP_MODE_MISSION`.

## 2. Cau truc thu muc

| Thu muc | Vai tro |
|---|---|
| `Core/` | Khoi tao MCU, clock, GPIO, ADC, DMA, I2C, timer, UART va interrupt. |
| `App/AGV_Mission/` | May trang thai cua nhiem vu: khoi hanh, cho hang, doc mau, chon nhanh, ket thuc. |
| `App/AGV_Motion/` | Vong dieu phoi chuyen dong; ket hop odometry, motion profile, bam line va toc do hai banh. |
| `App/Line_Tracking/` | Observer va bo dieu khien bam line. |
| `App/Load_Detect/` | Tao baseline Clear, phat hien vat the va phan loai mau trong nhiem vu. |
| `App/Motion_Profile/` | Tao van toc tham chieu va quy dao dung theo quang duong. |
| `App/Wheel_Control/` | Vong dieu khien toc do tung banh. |
| `App/Motor_Model/` | Feed-forward duty-toc do rieng theo banh va chieu quay. |
| `App/PID/` | Bo PID dung chung cho cac module. |
| `App/Robot_Config/` | Thong so co khi, encoder, dong co, PID, line, mau va nhiem vu. |
| `BSP/` | Driver muc board cho motor, encoder, line sensor, TCS34725, UART va timer. |
| `Test/` | Cac chuong trinh kiem tra encoder, motor, line, mau va motion. |
| `Tools/Python/` | Script monitor UART va mo phong C. |
| `Drivers/`, `cmake/` | STM32 CMSIS/HAL va cau hinh build CMake/CubeMX. |

File nen doc dau tien:

1. `Core/Src/main.c`: chon mode, khoi tao va vong lap chinh.
2. `App/Robot_Config/robot_config.h`: tham so dieu chinh.
3. `App/AGV_Mission/agv_mission.c`: trinh tu nhiem vu.
4. `App/AGV_Motion/agv_motion.c`: luong dieu khien chuyen dong moi chu ky.
5. Cac driver va bo dieu khien duoc lien ket trong bang cau truc thu muc.

## 3. Luong khoi dong va chu ky 10 ms

Khi khởi động, `main()` khởi tạo ngoại vi, UART và cảm biến line. Firmware nạp hiệu chuẩn từ flash nếu dữ liệu còn hợp lệ. Khi chưa có dữ liệu hợp lệ hoặc người dùng nhấn NRST, firmware đo lại hai mặt trắng và đen trước khi khởi tạo động cơ. Trong chế độ nhiệm vụ, sau bước hiệu chuẩn, `main()` khởi tạo động cơ, encoder, TCS34725, bộ điều khiển chuyển động và timer TIM2.

- Vong `while (1)` goi `AGV_Mission_Run()` de xu ly state machine va in telemetry.
- Ngat TIM2 goi `AGV_Motion_Tick()` theo chu ky 10 ms de cap nhat encoder, line va cac vong dieu khien.
- ADC line chay scan lien tuc va ghi ket qua vao buffer DMA. `LineSensor_Update()` xu ly snapshot buffer moi trong tick dieu khien; do do 10 ms la chu ky dieu khien/doc-xu-ly, khong phai trigger ADC dung moi 10 ms.
- TCS34725 duoc doc trong luong nhiem vu foreground, khong doc trong ngat dieu khien. Chu ky doc duoc gioi han boi `LOAD_SAMPLE_PERIOD_MS`.

### Tinh chu ky TIM2

Cau hinh clock dat SYSCLK = 72 MHz, APB1 chia 2. Clock timer APB1 duoc nhan doi khi APB1 prescaler khac 1, nen TIM2 nhan 72 MHz. Trong `BSP/Control_Timer/control_timer.c`:

$$
f_{\mathrm{tick}} = \frac{72\,000\,000}{7199+1}
                 = 10\,000\ \mathrm{Hz}
$$

Moi tick timer bang 0.1 ms. Khi `ROBOT_CONTROL_PERIOD_MS = 10`, auto-reload register la `10 * 10 - 1 = 99`:

$$
T_{\mathrm{update}} =
\frac{99+1}{10\,000}
= 0.010\ \mathrm{s}
= 10\ \mathrm{ms}
$$

`Core/Src/main.c` truyen `AGV_Motion_Tick` vao `ControlTimer_Init()`. `TIM2_IRQHandler()` chuyen su kien qua HAL, sau do `HAL_TIM_PeriodElapsedCallback()` goi callback da dang ky.

`ROBOT_CONTROL_DT_S` cung duoc dat la `0.010f`. Gia tri nay duoc truyen vao cac cap nhat encoder, motion profile va PID; neu thay chu ky timer thi can dam bao `dt` dong bo.

## 4. Luong nhiem vu day du

May trang thai trong `App/AGV_Mission/agv_mission.c`:

1. **`MISSION_WAIT_START`**: cho `AGV_START_DELAY_MS`. Neu TCS34725 khong khoi tao duoc thi chuyen sang fault.
2. **`MISSION_GO_LOAD`** đưa xe bám line và dò vạch ngang ngay từ khi bắt đầu chạy. Trong lúc đi, `LoadDetect_UpdateBaseline()` theo dõi mức sáng nền.
3. **`MISSION_WAIT_LOAD`**: xe da dung tai vung hang; cap nhat mau, xac nhan vat the va phan loai do/xanh.
4. **`MISSION_LOAD_SETTLE`** giữ phanh 1 giây sau khi xác nhận hàng và màu để người đặt hàng rút tay.
5. **`MISSION_GO_END`** cho xe bám line trở lại. Khi S3 thấy trắng và hai mắt sát bên S2, S4 thấy đen, xe bắt đầu ưu tiên nhánh trái cho hàng đỏ hoặc nhánh phải cho hàng xanh.
6. **`MISSION_FAULT`** báo lỗi khi khởi tạo cảm biến màu thất bại.

Trong mọi chế độ bám line, xe giữ phanh khi cả năm mắt đều dưới ngưỡng dò vạch 350/1000 trong hai chu kỳ liên tiếp. Log nhiệm vụ hiển thị `ST=3` trong lúc chờ. Khi ít nhất một mắt thấy vạch trong hai chu kỳ liên tiếp, xe tăng tốc lại từ 0 trên đoạn đang chạy. Nền trắng ở cuối đường cũng đưa xe vào trạng thái chờ vạch.

Hai doan duong mac dinh:

- Từ lúc xuất phát, xe phanh khi nhận vạch ngang 50 mm. Mẫu xác nhận yêu cầu S2/S3/S4 đạt ngưỡng đen 700/1000 và S1/S5 dưới ngưỡng trong hai lần cập nhật liên tiếp. Nếu chưa gặp vạch khi encoder đạt 1.750 mm, xe giảm về tốc độ đặt 120 mm/s và tiếp tục bám line.
- Sau khi rời điểm tải hàng, xe giảm về tốc độ đặt 150 mm/s khi encoder đạt 4.560 mm và vẫn bám line tới tín hiệu dừng. Cả hai mốc giảm tốc đều tính từ nơi xe bắt đầu đoạn tương ứng. Nếu đặt xe trước vạch tải ở một vị trí khác trên line, cảm biến vẫn có thể bắt được vạch trước mốc giảm tốc.

Mot tick motion trong `App/AGV_Motion/agv_motion.c` co thu tu:

1. Cap nhat encoder.
2. Cap nhat du lieu 5 mat line.
3. Cập nhật quãng đường, kiểm tra vạch tải hàng hoặc cuối line rồi cập nhật vận tốc đặt.
4. Tinh `omega_cmd` tu bo bam line, neu doan duong yeu cau bam line.
5. Giam toc theo do lech line, gioi han quay va tinh hai toc do banh.
6. Cap nhat duty motor qua wheel controller.

Khi xe ở trạng thái chờ vạch hoặc đã tới mục tiêu, `WheelControl_Hold()` giữ phanh động năng. Trong trạng thái chờ vạch, bộ điều khiển vẫn đọc cả năm mắt để phát hiện lúc vạch xuất hiện trở lại.

## 5. Cam bien va odometry

### 5.1. Nam mat line

ADC1 quét năm kênh PA0 đến PA4 và ghi kết quả qua DMA. Thứ tự vật lý từ S1 đến S5 là PA4, PA3, PA2, PA1, PA0. Firmware lấy trung bình 36 lượt quét cho mỗi mắt rồi chuẩn hóa theo hai giá trị hiệu chuẩn đen và trắng của mắt đó.

$$
q_i =
\operatorname{clamp}
\left(
1000\frac{raw_i-white_i}{black_i-white_i},
0,\ 1000
\right)
$$

Trong do `q_i = 0` gan voi nen trang va `q_i = 1000` gan voi vach den. Neu `black_i == white_i`, code tra ve 0 de tranh chia cho 0.

Mắt thấy vạch khi `q_i >= LINE_DETECT_THRESHOLD` (350/1000). Firmware mặc định tính đóng góp của mỗi mắt theo `c_i = max(q_i - 50, 0)` và dùng các đóng góp này để tính trung bình có trọng số của vị trí vạch.

$$
p =
\frac{\sum_{i \in A} w_i c_i}
     {\sum_{i \in A} c_i}
$$

`w_i` hien dat tu -2000 den +2000 tu trai sang phai. Chuyen sang millimet:

$$
d_{\mathrm{line}} =
p\frac{\mathrm{ROBOT\_SENSOR\_PITCH\_MM}}{1000}
$$

Vị trí dương nghĩa là vạch nằm bên phải. Firmware báo `LINE_LOST` khi không có mắt nào phát hiện vạch. Vị trí vạch được lọc EMA với hệ số 0,55 trước khi đưa vào bộ điều khiển.

Khi chưa chọn nhánh (`LINE_PREF_NONE`), tập `A` gồm cả năm mắt nếu ít nhất một mắt thấy vạch. Khi ưu tiên nhánh trái hoặc phải, firmware chỉ dùng nhóm mắt liền nhau thấy vạch ở phía được chọn. Nếu nhóm rộng hơn ba mắt, firmware lấy ba mắt ngoài cùng về phía đó.

### 5.2. Encoder va quang duong

TIM1 doc encoder banh trai, TIM4 doc encoder banh phai. Code tinh so count chenh lech giua hai tick, nhan `ENCODER_LEFT_SIGN`/`ENCODER_RIGHT_SIGN`, tich luy count va doi sang quang duong:

$$
N_{\mathrm{counts/rev}} =
PPR \times MULT \times GEAR
$$

$$
mm_{\mathrm{per\ count}} =
\frac{\mathrm{ROBOT\_WHEEL\_CIRCUMFERENCE\_MM}}
     {N_{\mathrm{counts/rev}}}
$$

$$
s_i = count_i \times mm_{\mathrm{per\ count}}
$$

Toc do raw moi tick la:

$$
v_{i,\mathrm{raw}} =
\frac{\Delta count_i \times mm_{\mathrm{per\ count}}}{dt}
$$

Toc do duoc loc EMA:

$$
v_i \leftarrow v_i + \alpha(v_{i,\mathrm{raw}}-v_i)
$$

Quang duong va toc do tam xe la trung binh hai banh:

$$
s = \frac{s_L+s_R}{2},
\qquad
v = \frac{v_L+v_R}{2}
$$

Toc do quay duong la re phai:

$$
\omega_{\mathrm{meas}} =
\frac{v_L-v_R}{W}
$$

`W` la `ROBOT_TRACK_WIDTH_MM`. Voi cau hinh hien tai, 11 PPR x4 x ti so truyen 30 = 1320 count/vong va chu vi 200 mm thi code tinh xap xi 0.1515 mm/count. Hay do chu vi banh va xac minh chieu encoder tren robot that.

## 6. Bám line theo mô hình Chương 5

Chế độ mặc định `LINE_LAW_STATE_FEEDBACK` dùng luật (5.27). `M` là trung điểm trục bánh, `C` là tâm dãy cảm biến và `l` là khoảng cách từ `M` tới `C`. Firmware quy ước chiều dương về **phải** cho sai số ngang, sai số góc và tốc độ quay. Đổi dấu cả ba đại lượng khi đối chiếu với quy ước dương về trái của Chương 5.

Dãy 5 mắt trả về vị trí vạch `d` so với tâm `C`. Ở đoạn thẳng với góc nhỏ, sai số tại `C` xấp xỉ `−d`. Bộ quan sát lưu `eC_hat` và `theta_hat`, rồi tính `e2_hat = eC_hat − l*theta_hat` để phản hồi tại `M`. Lệnh quay theo (5.27) là $\omega_{\rm cmd}=-k_2\hat e_2-k_3\sin(\hat\theta)$.

### Bộ quan sát

Encoder cung cấp `v_M=(vL+vR)/2` và tốc độ quay phải `omega_meas=(vL−vR)/W`. Với sai lệch đo trừ dự đoán `epsilon = −d − eC_hat` sau khi kẹp, firmware tích phân Euler với bước `dt`:

$$
\begin{aligned}
\hat e_{C,k+1} &= \hat e_{C,k} + dt\,[v_M\hat\theta_k+l\,\omega_{\rm meas}+(2\zeta_o\omega_o)\epsilon_k],\\
\hat\theta_{k+1} &= \hat\theta_k + dt\,[\omega_{\rm meas}+L_2\epsilon_k].
\end{aligned}
$$

Gain hiệu chỉnh của `eC_hat` bằng `L1 + l*L2` theo (5.18). Khi `v_M` từ `OBS_V_MIN_MM_S` trở lên, `L2 = ωo²/v_M`. Dưới ngưỡng này, firmware dùng `L2 = ωo²*v_M/OBS_V_MIN_MM_S²` cho chuyển động tiến để hiệu chỉnh góc giảm dần về 0 khi xe dừng. Khi mất vạch, bộ quan sát chỉ dự đoán từ encoder và giữ lệnh quay tối đa `LINE_LOST_HOLD_S`. Sau đó lệnh quay về 0 và bộ quan sát khởi tạo lại ở lần thấy vạch tiếp theo.

### Chọn hệ số

- `LINE_STATE_K2` tác động lên sai số ngang tại `M`. `LINE_STATE_K3` tác động lên góc lệch. Theo (5.26), ở vận tốc thiết kế $v_0$, có thể lấy $k_2=\omega_c^2/v_0$ và $k_3=2\zeta_c\omega_c$ để chọn bộ gain thử ban đầu.
- Với $v_0=400$ mm/s và bộ gain hiện tại, mô hình tuyến tính lý tưởng cho $\omega_c=6$ rad/s và $\zeta_c=0.5$. Bộ quan sát dùng $\omega_o=18$ rad/s và $\zeta_o=0.95$. Tại tốc độ này, $L_2=0.81$ rad/(mm·s) và $L_1+lL_2=34.2$ s⁻¹.
- `AGV_Motion` giới hạn thêm lệnh quay theo $|\omega|\leq 2v_{\rm cmd}/W$ để bánh trong không có tốc độ đặt âm. Vận tốc tiến đến từ motion profile và hệ số giảm tốc theo độ lệch vạch.
- Chứng minh Lyapunov trong Chương 5 xét đoạn thẳng, tốc độ tiến dương không đổi và phản hồi trạng thái lý tưởng. Trên cua, góc tiếp tuyến thay đổi và luật hiện hành không có bù độ cong của vạch. Đánh giá đáp ứng trên cua bằng mô phỏng và thử xe.

Hai chế độ `LINE_LAW_KANAYAMA` và `LINE_LAW_PID_LYAP` có bộ gain riêng. Khi thử cấu hình cũ, đổi `LINE_LAW` để dùng đúng quy ước và đơn vị của các gain cũ.

### Chạy mô phỏng và kiểm chứng

Dùng Python 3 và GCC cho máy tính. Ví dụ PowerShell với GCC (MSYS2 UCRT64) trong `PATH`:

```powershell
python Tools/Python/Sim/build.py build/sim/chapter5.exe
python Tools/Python/Sim/build.py build/sim/kanayama.exe '-DLINE_LAW=LINE_LAW_KANAYAMA'
.\build\sim\chapter5.exe csv=build/sim/red.csv
.\build\sim\chapter5.exe blue csv=build/sim/blue.csv
.\build\sim\chapter5.exe blue start=1200 csv=build/sim/shifted-start.csv
.\build\sim\chapter5.exe scale=0.85 csv=build/sim/encoder-scale.csv
.\build\sim\chapter5.exe v line-end=600 csv=build/sim/short-line.csv
.\build\sim\chapter5.exe line-end=600 line-return-ms=1000 csv=build/sim/line-return.csv
.\build\sim\chapter5.exe blue offset=-15 heading=-8 csv=build/sim/chapter5.csv
.\build\sim\kanayama.exe blue offset=-15 heading=-8
```

Để thử giá trị khác, truyền `-DLINE_STATE_K2=…`, `-DLINE_STATE_K3=…`, `-DOBS_STATE_WN=…` hoặc `-DAGV_CRUISE_SPEED_MM_S=…` khi build mô phỏng. `offset` là độ lệch ban đầu của `C` tính bằng mm, `heading` tính bằng độ, cả hai dương về phải. `L` và `W` thay đổi kích thước của xe mô phỏng để thử sai lệch so với cấu hình firmware. `blue` chọn nhánh xanh, mặc định là nhánh đỏ.

Tham số `start=1200` đặt xe gần vạch tải hơn 1.200 mm. Mô phỏng phanh ở vạch khi encoder mới đi khoảng 792 mm. Với `scale=0.85`, xe đi qua các giới hạn quãng đường cũ và vẫn phanh theo cảm biến ở cả hai điểm dừng. Hai lượt chạy mặc định đi đúng nhánh sau khi giữ phanh 1.000 ms kể từ lúc xác nhận màu.

Tham số `line-end=600` đặt điểm hết vạch trên đoạn thẳng, cách vị trí xuất phát danh nghĩa 600 mm. Xe phanh và giữ trạng thái chờ vạch. Thêm `line-return-ms=1000` để mô phỏng vạch xuất hiện trở lại sau 1 giây và kiểm tra xe tiếp tục tới điểm tải hàng.

Bảng dưới đây lưu kết quả so sánh hai luật bám line trước khi đổi điểm dừng tải hàng. Số liệu là RMS trung bình của 7 tình huống ở mỗi tốc độ hành trình, với gia tốc và giảm tốc 500 mm/s². Các tình huống gồm hai nhánh, lệch ban đầu, sai lệch kích thước và sai khác động cơ. Sai số tính theo khoảng cách từ tâm dãy mắt đến tim vạch trên đường dự kiến khi còn bám line.

| Tốc độ hành trình đặt (mm/s) | RMS luật cũ (mm) | RMS luật (5.27) (mm) |
|---:|---:|---:|
| 250 | 5.11 | 2.48 |
| 325 | 6.02 | 2.83 |
| 400 | 6.70 | 3.40 |
| 500 | 7.24 | 4.68 |

Trong đợt so sánh này, luật (5.27) hoàn thành 28/28 lượt và không mất vạch trong khoảng bám được tính. Mô phỏng dùng mô hình động cơ bậc nhất, encoder và dãy cảm biến giả lập.

## 7. Quy dao van toc va dong hoc hai banh

### 7.1. Motion profile dung theo quang duong

Trong `App/Motion_Profile/motion_profile.c`, các đoạn dừng theo encoder như test chạy thẳng dùng sai số quãng đường còn lại. Các đoạn nhiệm vụ dùng cùng giới hạn tăng giảm tốc để giữ vận tốc được đặt cho tới khi có tín hiệu dừng.

$$
e = s_{\mathrm{target}}-s
$$

Quy dao phanh dua tren:

$$
v_{\mathrm{brake}}=\sqrt{2ae}
$$

Gan dich, code them luat tuyen tinh de giam do doc:

$$
v_{\mathrm{linear}}=K_s e
$$

Van toc mong muon la gia tri nho nhat giua hai luat tren va toc do cruise, sau do ap dung toc do floor va gioi han gia toc:

$$
v_{\mathrm{des}} =
\min\left(\sqrt{2ae},K_s e,v_{\mathrm{cruise}}\right)
$$

Doan code gioi han thay doi van toc moi tick:

$$
\Delta v_{\mathrm{up}}\le a_{\mathrm{accel}}dt
$$

$$
\Delta v_{\mathrm{down}}\ge -1.5\,a_{\mathrm{decel}}dt
$$

Khi `e <= AGV_STOP_TOL_MM`, profile bao da den dich va tra van toc 0.

### 7.2. Giam toc khi lech line va inverse kinematics

`AGV_Motion_Run()` giam toc khi do lech line lon:

$$
k_{\mathrm{slow}} =
1-g\cdot
\min\left(\frac{|d_{\mathrm{line}}|}{d_{\mathrm{ref}}},1\right)
$$

$$
v_{\mathrm{cmd}}=v_{\mathrm{ref}}k_{\mathrm{slow}}
$$

Neu dang chay nhanh hon toc do toi thieu bam line, code giu `v_cmd` khong thap hon `AGV_MIN_TRACK_SPEED_MM_S`.

Tu toc do tien va toc do quay, toc do tham chieu hai banh:

$$
v_L=v_{\mathrm{cmd}}+\frac{\omega_{\mathrm{cmd}}W}{2}
$$

$$
v_R=v_{\mathrm{cmd}}-\frac{\omega_{\mathrm{cmd}}W}{2}
$$

De banh trong khong can dao chieu khi xe dang re, code gioi han:

$$
|\omega_{\mathrm{cmd}}|
\le \frac{2v_{\mathrm{cmd}}}{W}
$$

## 8. Vong dieu khien toc do va model dong co

### 8.1. Model feed-forward

Trong `App/Motor_Model/motor_model.c`, moi banh va moi chieu co gain/deadband rieng. Vi du voi chieu tien:

$$
v = G_{\mathrm{fwd}}(u-DB_{\mathrm{fwd}})
\quad \text{khi }u>DB_{\mathrm{fwd}}
$$

Chieu lui:

$$
v = G_{\mathrm{rev}}(u+DB_{\mathrm{rev}})
\quad \text{khi }u<-DB_{\mathrm{rev}}
$$

Trong do `u` la duty co dau theo phan tram, `v` la mm/s. Ham nguoc tao duty feed-forward:

$$
u_{\mathrm{ff}} =
\begin{cases}
\frac{v_{\mathrm{ref}}}{G_{\mathrm{fwd}}}+DB_{\mathrm{fwd}},
&v_{\mathrm{ref}}>1\\
\frac{v_{\mathrm{ref}}}{G_{\mathrm{rev}}}-DB_{\mathrm{rev}},
&v_{\mathrm{ref}}<-1\\
0,&|v_{\mathrm{ref}}|\le1
\end{cases}
$$

### 8.2. PI toc do

Moi banh co gain PI rieng theo rpm. Code chia gain theo `ROBOT_MM_S_PER_RPM` de dung sai so mm/s. Hai banh dung cung `WHEEL_INTEGRAL_LIMIT`.

$$
e_i=v_{i,\mathrm{ref}}-v_{i,\mathrm{encoder}}
$$

$$
u_{\mathrm{trim},i}
=K_p e_i+I_i,
\qquad
I_i\leftarrow I_i+K_i e_i dt
$$

Duty cuoi ket hop feed-forward va trim:

$$
u_i=\operatorname{clamp}
\left(u_{\mathrm{ff},i}+u_{\mathrm{trim},i},-100,100\right)
$$

Code dieu chinh gioi han PID trim theo `u_ff` de tong duty khong vuot +/-100%. PID co anti-windup va gioi han tich phan.

### 8.3. Xuat duty va phanh

`BSP/Motor/motor.c` dieu khien TB6612FNG bang:

- TIM3 CH1/CH2 cho PWM hai motor.
- GPIO chon chieu quay.
- Duty phan tram duoc doi sang khoang PWM 0..3599.
- `Motor_BrakeAll()` dung phanh dong nang; `Motor_StopAll()` tha motor (coast); `Motor_Disable()` tha motor va dua driver vao standby.

## 9. Doc va phan loai hang

`BSP/Color_Sensor/tcs34725.c` khoi tao TCS34725 qua I2C1, kiem tra ID, dat thoi gian tich phan khoang 50.4 ms va gain 4x. Moi lan doc, code lay 4 kenh Clear, Red, Green, Blue.

Trong luc xe chua den hang, `LoadDetect_UpdateBaseline()` cap nhat baseline Clear bang EMA:

$$
b_{k+1}=b_k+\frac{x_k-b_k}{8}
$$

Khi cho hang, code tinh:

$$
T = \frac{b \times \mathrm{LOAD\_PRESENT\_PCT}}{100}
+ \mathrm{LOAD\_PRESENT\_DELTA}
$$

$$
\mathrm{present}
\iff |Clear-b|>T
$$

Sau khi phat hien hang, code doi `LOAD_CONFIRM_MS/2` dau truoc khi cong mau RGB vao tong; sau `LOAD_CONFIRM_MS`, phan loai tren tong mau:

$$
Red \iff 10\sum R > D\sum B
$$

$$
Blue \iff 10\sum B > D\sum R
$$

Nhiệm vụ dùng `D = LOAD_COLOR_DOMINANCE_X10 = 13`. Tổng R phải vượt 1,3 lần tổng B để xác nhận hàng đỏ và ngược lại để xác nhận hàng xanh. Nếu cả hai điều kiện đều chưa đạt, firmware lấy mẫu lại. Chế độ test màu dùng hàm `TCS34725_ClassifyColor()` của driver.

## 10. Cac thong so cau hinh

Thông số chính nằm trong `App/Robot_Config/robot_config.h`. Ngưỡng dò line và các giá trị hiệu chuẩn dự phòng nằm trong `BSP/Line_Sensor/line_sensor.h`. Hiệu chuẩn đo trên xe được lưu vào flash.

### Chu ky va co khi

| Macro | Y nghia | Gia tri hien tai |
|---|---|---:|
| `ROBOT_CONTROL_PERIOD_MS` | Chu ky TIM2 | 10 ms |
| `ROBOT_CONTROL_DT_S` | `dt` truyen vao controller | 0.010 s |
| `ROBOT_WHEEL_CIRCUMFERENCE_MM` | Chu vi banh trong odometry | 200 mm |
| `ROBOT_TRACK_WIDTH_MM` | Khoang cach tam hai banh | 200 mm, can do |
| `ROBOT_SENSOR_DIST_MM` | Khoang cach truc banh den hang mat | 45.5 mm |
| `ROBOT_SENSOR_PITCH_MM` | Khoang cach giua hai mat line | 15 mm |

### Encoder va motor

| Macro | Y nghia | Gia tri hien tai |
|---|---|---:|
| `ROBOT_ENC_PPR` | Xung encoder moi vong truc motor | 11 |
| `ROBOT_ENC_MULT` | He so dem quadrature | 4 |
| `ROBOT_GEAR_RATIO` | Ti so truyen | 30 |
| `ENCODER_LEFT_SIGN`, `ENCODER_RIGHT_SIGN` | Chuan hoa chieu count | `+1`, `-1` |
| `ENCODER_SPEED_ALPHA` | He so loc toc do EMA | 0.4 |
| `MOTOR_L/R_GAIN_FWD/REV` | Gain model moi banh/chieu | Rieng tung banh |
| `MOTOR_L/R_DB_FWD/REV` | Deadband model moi banh/chieu | Rieng tung banh |
| `MOTOR_LEFT_REVERSE`, `MOTOR_RIGHT_REVERSE` | Dao chieu dau duty phan cung | 0 |
| `WHEEL_L_KP_RPM`, `WHEEL_L_KI_RPM` | He so PI banh trai, sai so theo rpm | 0.50643, 5.7877 |
| `WHEEL_R_KP_RPM`, `WHEEL_R_KI_RPM` | He so PI banh phai, sai so theo rpm | 0.50218, 5.2861 |
| `WHEEL_INTEGRAL_LIMIT` | Gioi han tich phan PI toc do | 40% |

### Van toc va bam line

| Macro | Y nghia | Gia tri hien tai |
|---|---|---:|
| `AGV_CRUISE_SPEED_MM_S` | Tốc độ hành trình mặc định | 400 mm/s |
| `AGV_ACCEL_MM_S2` | Gioi han tang toc | 500 mm/s^2 |
| `AGV_DECEL_MM_S2` | Giam toc thong thuong | 500 mm/s^2 |
| `AGV_POS_GAIN_KS` | He so luat dung tuyen tinh gan dich | 8 |
| `AGV_STOP_FLOOR_MM_S` | Toc do floor motion profile | 30 mm/s |
| `AGV_STOP_TOL_MM` | Sai so vi tri xem la da den | 1 mm |
| `AGV_MIN_TRACK_SPEED_MM_S` | Toc do toi thieu khi bam line | 100 mm/s |
| `AGV_CURVE_SLOW_GAIN` | Muc giam toc theo do lech | 0.30 |
| `AGV_CURVE_SLOW_REF_MM` | Do lech de dat muc giam toc toi da | 35 mm |
| `LINE_STATE_K2`, `LINE_STATE_K3` | Gain ngang tại M và gain góc của (5.27) | 0,09 rad/(s·mm), 6 rad/s |
| `OBS_STATE_WN`, `OBS_ZETA` | Tần số riêng và hệ số tắt dần của bộ quan sát | 18 rad/s, 0,95 |
| `OBS_V_MIN_MM_S` | Moc toc do de giam hieu chinh goc | 150 mm/s |
| `OBS_INNOV_MAX_MM`, `OBS_THETA_MAX_RAD` | Gioi han sai lech do du doan va goc uoc luong | 12 mm, 0.8 rad |
| `LINE_LOST_HOLD_S` | Thoi gian giu omega khi mat line | 0.15 s |
| `LINE_OMEGA_MAX` | Gioi han toc do quay line controller | 10 rad/s |

### Line sensor, mau va duong nhiem vu

| Macro/nhom | Y nghia |
|---|---|
| `LINE_S1..S5_BLACK/WHITE` | ADC calib tung mat tren vach den/nen trang. Gia tri hien tai chi la vi du. |
| `LINE_DETECT_THRESHOLD` | Nguong `q_i` de xem mat do thay vach. |
| `LINE_WEIGHT_S1..S5` | Toa do trong so tung mat, tu trai sang phai. |
| `LOAD_PRESENT_PCT`, `LOAD_PRESENT_DELTA` | Nguong thay doi Clear de phat hien hang. |
| `LOAD_CONFIRM_MS` | Thoi gian phai on dinh truoc khi chot hang/mau. |
| `LOAD_SAMPLE_PERIOD_MS` | Chu ky doc TCS34725 tu state machine. |
| `LOAD_COLOR_DOMINANCE_X10` | Hệ số so sánh tổng R và B. Giá trị 13 tương ứng với 1,3 lần. |
| `AGV_LOAD_ZONE_DIST_MM` | Vạch ngang tải hàng cách điểm xuất phát 2.000 mm. |
| `AGV_LOAD_SLOW_DIST_MM`, `AGV_LOAD_SLOW_SPEED_MM_S` | Bắt đầu giảm tốc trước vạch 250 mm, với tốc độ tiếp cận đặt 120 mm/s. |
| `AGV_LOAD_MARKER_BLACK_THRESHOLD`, `AGV_LOAD_MARKER_CONFIRM_SAMPLES` | Ngưỡng đen 700/1000 với hai lần cập nhật liên tiếp để xác nhận vạch. |
| `AGV_END_PATH_LENGTH_MM` | Quãng đường danh nghĩa 4.710 mm dùng để tính mốc giảm tốc sau khi tải hàng. |
| `AGV_END_SLOW_DIST_MM`, `AGV_END_SLOW_SPEED_MM_S` | Bắt đầu giảm tốc trước mốc danh nghĩa 150 mm, với tốc độ tiếp cận đặt 150 mm/s. |
| `AGV_LINE_PAUSE_SAMPLES`, `AGV_LINE_RESUME_SAMPLES` | Hai chu kỳ liên tiếp mất vạch để phanh hoặc thấy lại vạch để chạy tiếp. |
| `AGV_BRANCH_RED`, `AGV_BRANCH_BLUE` | Hàng đỏ đi nhánh trái và hàng xanh đi nhánh phải. |
| `AGV_START_DELAY_MS` | Tre truoc khi khoi hanh. |
| `AGV_LOAD_SETTLE_MS` | Chờ 1.000 ms sau khi xác nhận hàng và màu. |

Khong nen thay `ROBOT_CONTROL_PERIOD_MS` ma bo quen `ROBOT_CONTROL_DT_S`; tuong tu, cac thong so co khi can phu hop voi kich thuoc robot that.

## 11. Che do test va hieu chuan

Chon mode bang macro `APP_MODE` trong `Core/Src/main.c`, build va nap firmware lai.

| Gia tri | Mode | Muc dich |
|---:|---|---|
| 0 | `APP_MODE_MISSION` | Nhiem vu day du. |
| 1 | `APP_MODE_ENCODER_TEST` | Dung motor, xoay tay tung banh, xem count/chieu/distance. |
| 2 | `APP_MODE_SPEED_TEST` | Đặt lần lượt 0, 150, 500 và 100 mm/s, đồng thời in tốc độ và duty hai bánh. |
| 3 | `APP_MODE_STRAIGHT_TEST` | Chạy thẳng 2.000 mm với tốc độ hành trình đặt 500 mm/s. |
| 4 | `APP_MODE_FOLLOW_TEST` | Bám line tối đa 3.000 mm, tạm dừng trên nền trắng và chạy tiếp khi thấy lại vạch. |
| 5 | `APP_MODE_LINE_SENSOR_TEST` | In RAW, normalized, vi tri va line status. |
| 6 | `APP_MODE_COLOR_TEST` | In RGB/C va ket qua classifier helper cua TCS34725. |
| 7 | `APP_MODE_DUTY_TEST` | Do model duty-toc do cho trai/phai va tien/lui. |
| 8 | `APP_MODE_LINE_CALIB` | Chế độ hiệu chuẩn, xe đứng yên sau khi kiểm tra hoặc cập nhật hiệu chuẩn lúc khởi động. |

Trinh tu hieu chuan de de khoanh vung loi:

1. Dùng mode hiệu chuẩn (`8`) và nhấn NRST để đo lại. Đặt cả năm mắt trên nền trắng khi LED PC13 nháy chậm. Khi LED nháy nhanh, đặt một miếng đen phủ cả năm mắt. Firmware cần khoảng 10 giây ổn định cho mỗi mặt rồi lưu giá trị vào flash. Dùng mode cảm biến (`5`) để kiểm tra thứ tự S1–S5 và `POS` dương khi vạch nằm bên phải xe.
2. **Encoder (`1`)**: xoay tay tung banh dung chieu; count phai tang khi banh quay theo chieu tien da quy uoc. Xac minh encoder trai/phai khong bi doi.
3. **Model motor (`7`)**: chi test khi ke banh khoi san; chay het ca bon to hop motor/chieu, dung `GAIN/DB` in ra de cap nhat config.
4. **Vong toc do (`2`)**: so sanh `ref`, `vL`, `vR`, duty. Sau khi model feed-forward on dinh moi tinh chinh PI.
5. **Chay thang (`3`)**: kiem tra dau encoder, toc do hai banh va odometry.
6. Đo lại `ROBOT_TRACK_WIDTH_MM` và `ROBOT_SENSOR_DIST_MM`. Đặt `AGV_CRUISE_SPEED_MM_S` ở 250 mm/s cho bản test mode (`4`). Chạy trên đoạn thẳng với độ lệch nhẹ về hai phía, rồi qua cua và tăng dần đến tốc độ nhiệm vụ 400 mm/s khi xe bám ổn định. Dùng cùng vạch và điều kiện khởi đầu khi so sánh hai bộ gain. Nếu `w100` đổi dấu nhanh theo `th1000` trong khi `d10` ít đổi, thử giảm `OBS_STATE_WN`. Nếu hồi tâm chậm, tăng `LINE_STATE_K2` từng bước nhỏ và theo dõi dao động. Nếu sai số vượt qua tim vạch nhiều lần và `w100` chưa chạm giới hạn, thử tăng `LINE_STATE_K3`.
7. Trong mode nhiệm vụ (`0`), kiểm tra xe giảm tốc và báo `AT LOAD ZONE` khi dừng tại vạch. Đặt từng màu hàng để kiểm tra `CARGO: RED` hoặc `CARGO: BLUE`, thời gian giữ phanh và nhánh xe đi.

`APP_MODE_MOTOR_TEST` chua duoc khai bao trong `main.c`; `Test/Motor_Test/motor_test.c` co ham test motor rieng nhung khong duoc goi boi cac nhanh mode hien tai.

### UART/log

UART3 duoc truu tuong hoa boi `BSP/UART/bsp_uart.c`; cac test va mission in ket qua bang `BSP_UART_Printf()`. Mot so log:

- Encoder test: `CNT_L`, `CNT_R`, `DIST_L`, `DIST_R`, `V_L`, `V_R`.
- Speed test: `t_ms,ref,vL,vR,duL_x10,duR_x10`.
- Follow test ở USART3, 115200 baud. `d10/10` là vị trí vạch so với C (mm), `eM10/10` là sai số ước lượng tại M (mm), `th1000/1000` là góc ước lượng (rad). Chia `w100` và `wmeas100` cho 100 để so sánh lệnh quay và tốc độ quay đo được (rad/s). `line=1` nghĩa là có vạch, `line=0` là mất vạch.
- Cho hang: Clear/R/G/B, baseline, threshold va `PRESENT`.

Float trong mot so log duoc nhan scale va ep sang so nguyen de phu hop cau hinh newlib-nano. Vi du `D10` can chia 10 de ra mm; `W100` can chia 100 de ra rad/s; `TH1000` can chia 1000 de ra rad.

`Tools/Python/line_sensor_monitor.py` doc output cua line sensor test qua serial; sua `COM_PORT` va baudrate cho dung may. `Tools/Python/color_sensor_monitor.py` la serial monitor don gian; test firmware hien in dong CSV.

### Ghi UART và vẽ đồ thị

Sau khi nạp firmware mới, dùng mode nhiệm vụ (`0`) hoặc test bám line (`4`). Nếu dùng USB–UART 3,3 V, nối `PB10` (TX của xe) vào RX của bộ chuyển đổi và nối chung GND. Đóng serial monitor nếu cổng COM đang được dùng.

Mở PowerShell trong thư mục dự án và thay `COM6` bằng cổng trên máy.

```powershell
python -m pip install pyserial matplotlib
python Tools/Python/plot_uart.py COM6 data/run_01.csv
```

Nếu môi trường `build/telemetry-venv` đã được chuẩn bị, chạy `./build/telemetry-venv/Scripts/python.exe` thay cho `python` và bỏ qua bước cài thư viện.

Chạy lệnh trước khi xe xuất phát. Khi xong, nhấn **Ctrl+C** để lưu `data/run_01.csv` và xuất hai ảnh riêng `data/run_01_rpm.png` (RPM hai bánh) và `data/run_01_do_lech.png` (độ lệch ngang tính bằng mm). Đặt tên CSV mới cho mỗi lượt chạy. Cả hai ảnh có trục thời gian tính bằng giây. Độ lệch dương khi vạch nằm bên phải tâm dãy mắt. Khi mất vạch, CSV để trống giá trị độ lệch.

## 12. Cac diem can xac minh tren phan cung

- Cac gia tri BLACK/WHITE trong `line_sensor.h` duoc ghi la vi du; can calib tren dung mat san va chieu cao cam bien.
- `ENCODER_TEST` comment trong source noi mot vong banh tuong ung khoang 100 mm, nhung cau hinh hien tai (`circumference = 200 mm`, 1320 count/vong) tinh ra 200 mm/vong. Hay do lai chu vi va cap nhat comment/cau hinh theo banh that.
- Classifier test mode 6 khac classifier nhiem vu: `TCS34725_ClassifyColor()` so ty le R tren tong RGB, trong khi `LoadDetect` so sanh R voi B theo nguong dominance.
- `MOTOR_LEFT_REVERSE`/`MOTOR_RIGHT_REVERSE` duoc ap dung trong API duty; API speed truc tiep (`Motor_SetSpeed`) khong su dung cac macro nay.
- Bao dam cap nhat dung encoder sign, motor direction va thuat toan nhan dang nhanh truoc khi tang toc do xe.
- Cac ket qua Lyapunov la dua tren mo hinh/gia thiet; saturate, chu ky roi rac, delay sensor, sai so co khi va ma sat co the lam response thuc te khac phan tich ly tuong.

## 13. Build

Du an dung CMake preset `Debug`/`Release`, Ninja va ARM GNU toolchain. Can cai dat CMake (toi thieu 3.22), Ninja va `arm-none-eabi-gcc` nam trong PATH.

```sh
cmake --preset Debug
cmake --build --preset Debug
```

Artifact firmware du kien: `build/Debug/AGV_ROBOT.elf`. CMake presets co them `Release`:

```sh
cmake --preset Release
cmake --build --preset Release
```

`Tools/Python/Sim/build.sh` la script mo phong C rieng, dung GCC host va stub HAL; no khong thay the build firmware ARM. Script nay su dung Bash va Python3.

## 14. Ghi chu ve cong thuc Markdown

Cong thuc trong tai lieu dung khoi display math `$$ ... $$` de cac renderer Markdown ho tro MathJax hien thi ro rang. Cac ten macro trong code duoc viet trong backtick de khong bi Markdown hieu nham.
