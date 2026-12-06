> 鍘嗗彶璇︾粏璇存槑銆傛祴璇曞凡绉诲埌 `tools/regression/`锛沗data/*.csv` 鏃ュ織宸茬Щ鍒?`data/logs/`銆備互褰撳墠 `README.md` 涓哄噯銆?

# Robin_24G_Car 浼犳劅鍣ㄦ牎鍑嗕笌鐩戣宸ュ叿锛堟搷浣滄墜鍐岋級

鍥涗釜鍛戒护琛屽伐鍏?+ 涓や釜鍏辩敤妯″潡 + 涓€涓嚜娴嬭剼鏈細

| 鏂囦欢 | 鐢ㄩ€?|
|---|---|
| `imu_axis_map.py` | 浼犳劅鍣ㄨ酱 鈫?鏈轰綋 FRD 鏄犲皠锛堝叚闈㈡憜娉曪級 |
| `accel_six_face_cal.py` | 鍔犻€熷害璁″叚闈㈡牎鍑?/ 鍗曢潰琛ユ祴 |
| `gyro_bias_cal.py` | 闄€铻轰华闈欐闆跺亸 |
| `uart_sensor_monitor.py` | 鍏酱/鍙版灦/鍘嗗彶鑱旇皟瑙ｆ瀽锛沗--arm-debug` 杩涘叆涓撶敤瑙ｉ攣璇婃柇 GUI |
| `arm_debug_monitor.py` | 瑙ｉ攣璇婃柇 GUI/CSV 鐘舵€佹満锛氬惎鍔ㄣ€佹敹鍖呫€佽В閿佸垽瀹氥€丳WM銆侀攣鍥?|
| `uart_proto.py` | 0x269A / 0x269B 甯цВ鏋愶紙绾爣鍑嗗簱锛岃涓婇潰鍑犱釜宸ュ叿鍏辩敤锛?|
| `calib_common.py` | 涓変釜鏍″噯宸ュ叿鍏辩敤鐨勪覆鍙ｆ灇涓?鍙敹鏁版嵁婧愩€佽緭鍑洪槻瑕嗙洊銆丗RD 鏄犲皠鏍￠獙銆佸潎鍊?鏍囧噯宸?|
| `test_l400_monitor.py` | L400 瑙ｆ瀽銆佸垎鍧楁敹鍖呫€佷袱浠?CSV 涓庢ā鎷熼噰闆嗚嚜娴?|
| `test_euler_normalize.c` | UserEuler 姝ｅ父 2.5ms銆?0ms 闀块棿闅斻€佸ぇ鍗曟鍜屾崯鍧忓洓鍏冩暟鐨勪富鏈轰晶鍥炲綊 |
| `test_euler_div.c` | 绉垎 `%10000` 鏀逛负鍟嗘眰浣欏悗锛屾璐熻緭鍏?q/dq_rem 閫愮偣涓€鑷村拰寮傚父姝ラ暱淇濇姢 |
| `test_l400_motor.c` | 娣锋帶淇话/鍋忚埅绗﹀彿锛?00ms 0002 鑴夊啿/閲嶅鍖?鏃犳晥鍖咃紱0001 鎬ュ仠浼樺厛鍜屾柊浜嬩欢瑙ｉ攣 |
| `test_flight_modules.c` | RcInput 鏄犲皠/蹇冭烦/200ms/500ms 瓒呮椂銆佸鐜洰鏍?鍋忚埅鐩撮€氥€佸唴鐜?P=64/256 |
| `test_flight_order.c` | 鐪熷疄 FlightLoop 鍖呰矾寰勶細0001 鍏堟竻 PWM锛涢噰鏍峰墠澶辫仈/鎸囦护瓒呮椂娓?PWM |
| `test_flight_startup.c` | 鐪熷疄鍚姩璺緞锛氣垝10/0/鈭?010mg 闈欑疆 500ms 鍚庡氨缁紝鍐嶅彂鍚堟硶 0002 瑙ｉ攣 |
| `test_flight_arm_startup.c` | 璇婃柇鍚姩璺緞锛欰DB/ADI 鐪熷疄鍙戦€侊紝闈欑疆缁熻闈為浂 |
| `test_flight_compat.c` | b3cb56f 鍙傝€冨叕寮?vs 褰撳墠锛氬洓璺?PWM銆佹璐熷樊鍔ㄣ€侀檺骞呫€佹晠闅滈噸瑙ｉ攣 |
| `test_flight_log.c` | FlightLog 绌虹洏/鍐欐弧/鍗婇〉鏂數/CRC/鍦板潃/Q15+32768 鍥炲綊 |
| `test_flight_log_integration.c` | 鐪熷疄 FlightLoop 鍚姩/閲囨牱/鎬ュ仠 + 閬ユ帶鎸夐敭 + Python 瀵煎嚭 |
| `test_flight_log_states.c` | 鎸佺画閿佸畾閲囬泦銆佽В閿佲啋澶辫仈/瓒呮椂銆丳WM 鍏堝綊闆躲€丏ropped |
| `test_flash_fw_check.c` | 鐪熷疄 CRC 鍑芥暟 + Flash 妗╋細0xB000/256 杈圭晫/鍧?CRC/瓒婄晫 |
| `flight_log_export.py`（已移除） | BDT 鍘熷鏃ュ織鍖鸿浆 CSV锛屾牎楠岄〉/璁板綍 CRC 骞惰绠楁鎷夎 |
| `test_flight_arm_debug.c` | 璇婃柇鍗忚/闃熷垪锛欰DB/ADS/ADI/ADU/ADG/ADO/ADL/ADE銆侀暱搴?鈮?60銆乁ART 蹇欓噸璇?|
| `test_arm_debug_monitor.py`（已移除） | 浜旂 GUI/CSV 鍦烘櫙锛欼MU 澶辫触銆佹棤 0002銆佹补闂ㄦ嫆缁濄€侀攣鍥炪€佹甯?PWM |
| `test_package_bin.py` | 0x4000+bin 鈮?xF000 鎵撳寘闂細瓒呴檺闈為浂涓斾笉瑕嗙洊浜や粯鏂囦欢 |
| `check_bin_size.py` | 鏈€缁?.bin 搴旂敤鍖轰笂闄愭鏌ワ紱瓒呴檺闈為浂閫€鍑?|
| `package_flight_control.py` | 妫€鏌ュ昂瀵稿悗鍘熷瓙鍙戝竷浜や粯闀滃儚 |
| `patch_flight_build.py` | 鎶婃媶鍒嗗悗鐨?7 涓鎺?.c/.o/瑙勫垯鍐欏叆 TC32 subdir.mk锛堝彲閲嶅杩愯锛?|
| `test_l400_diag.c` | A/B 鐘舵€佹満 2s/10s銆佸け鏁堥噸璁℃椂銆佹帀閾句腑姝€乁ART 蹇欏緟鍙戝洖褰?|

涓変釜鏍″噯宸ュ叿鐨勫懡浠ゃ€佸弬鏁般€侀噰鏍峰垽瀹氥€丣SON 鏍煎紡鍜屽崟闈㈣ˉ娴嬭兘鍔涗繚鎸佷笉鍙橈紱
閲嶅鐨勪覆鍙?杈撳嚭/FRD 鏍￠獙浠ｇ爜宸叉敹杩?`calib_common.py`锛岄檧铻烘爣瀹氬紑濮嬫椂
娓呯┖涓插彛绉帇鐨勮涓轰篃淇濈暀銆?

---

## 0. 鍑嗗

**渚濊禆**锛圥ython 3.9+锛夛細

```powershell
python -m pip install pyserial
```

锛堝彧鏈?`uart_sensor_monitor.py` 鐢绘洸绾挎椂杩橀渶瑕?`matplotlib`銆乣numpy`锛沗--no-plot` 鍜屼笁涓牎鍑嗗伐鍏蜂笉闇€瑕併€傦級

**鎺ョ嚎**锛氶鏈?UART **TX 鈫?USB 涓插彛 RX**锛屼袱鏉?*鍏卞湴锛圙ND锛?*锛?15200-8-N1銆?
宸ュ叿**鍙帴鏀?*锛屼笉鍚戦鏈哄彂閫佷换浣曟寚浠ゃ€?

**涓插彛鐙崰**锛氬悓涓€鏃堕棿鍙兘鏈変竴涓▼搴忓崰鐢?COM 鍙ｃ€傚紑鏍″噯宸ュ叿鍓嶅厛鍏虫帀鐩戣鍣ㄣ€佷覆鍙ｅ姪鎵嬨€?
IoT Studio 鐨勪覆鍙ｇ獥鍙ｇ瓑锛涘惁鍒欎細鎻愮ず"鎵撳紑涓插彛澶辫触"銆?

**鎵?COM 鍙?*锛?

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
python imu_axis_map.py --list
```

涓嬮潰鎵€鏈夊懡浠ら兘鍦?`E:\娉℃搏绾搁鏈篭code\tools` 鐩綍涓嬫墽琛岋紝鎶?`COM12` 鎹㈡垚瀹為檯绔彛銆?
缁撴灉缁熶竴鍐欏埌 `..\data\`锛堣鐩綍涓嶅叆 git锛夈€傛墍鏈夊伐鍏烽兘**涓嶈鐩?*鍚屽悕缁撴灉鏂囦欢锛?
宸插瓨鍦ㄦ椂浼氳嚜鍔ㄥ姞 `_1`銆乣_2` 鍚庣紑锛堝崟闈㈣ˉ娴嬪姞 `--replace` 鏃舵墠鐩存帴瑕嗙洊锛夈€?

---

## 1. FRD 杞存槧灏勶紙鍏堝仛杩欎竴姝ワ級

纭畾浼犳劅鍣ㄧ殑 X/Y/Z 涓庢満浣撳潗鏍囷紙**+X 鍓嶃€?Y 鍙炽€?Z 涓?*锛夌殑瀵瑰簲鍏崇郴锛屽悗闈袱涓牎鍑嗛兘鐢ㄥ埌瀹冦€?

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
python imu_axis_map.py --port COM12 --out "..\data\imu_axis_map_frd.json"
```

**鎽嗘斁**锛氬伐鍏锋寜椤哄簭鎻愮ず 6 涓Э鎬侊紝姣忎釜鎽嗗ソ鍚庡湪鐢佃剳涓婃寜 Enter锛岄噰 1.2 s 鑷姩璁板綍銆?
椤哄簭鍥哄畾涓?+Z銆?Y銆?X銆?Z銆?Y銆?X锛屽叏閮ㄦ槸"鏈轰綋鏌愯酱鏈濅笅"锛?

| 椤哄簭 | 濮挎€?| 鐗╃悊鎽嗘硶 |
|---|---|---|
| 1 | 鏈轰綋 +Z 鏈濅笅 | 姝ｆ斁锛氭満鑵规湞涓嬨€佹満澶存湞鍓?|
| 2 | 鏈轰綋 +Y 鏈濅笅 | 鍙充晶鏈濅笅锛氬彸鏈虹考鍦ㄤ笅銆佹満韬晶绔?|
| 3 | 鏈轰綋 +X 鏈濅笅 | 鏈哄ご鏈濅笅锛氭満澶村瀭鐩村悜涓嬨€佹満灏炬湞涓?|
| 4 | 鏈轰綋 -Z 鏈濅笅 | 鍊掓斁锛氭満鑵规湞涓娿€佹満鑳屾湞涓?|
| 5 | 鏈轰綋 -Y 鏈濅笅 | 宸︿晶鏈濅笅锛氬乏鏈虹考鍦ㄤ笅銆佹満韬晶绔?|
| 6 | 鏈轰綋 -X 鏈濅笅 | 鏈哄熬鏈濅笅锛氭満澶村瀭鐩村悜涓娿€佹満灏炬湞涓?|

鍏佽杞诲井鍊炬枩锛堜富杞?鈮?.5g锛夛紝浣嗘檭鍔ㄣ€佷富杞翠笉鏄庝細瑕佹眰閲嶉噰銆傚伐鍏蜂細妫€鏌ユ鍙嶅绉版€с€?
涓夎酱涓€涓€瀵瑰簲銆佽鍒楀紡 +1锛屼笉閫氳繃灏辨彁绀哄鏍稿搴旀憜娉曚笖涓嶅啓鏂囦欢銆?

**杈撳嚭**锛歚..\data\imu_axis_map_frd.json`锛堢煩闃垫柟鍚?`v_frd = R 脳 v_sensor`锛夈€?

---

## 2. 鍔犻€熷害璁″叚闈㈡牎鍑?

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
python accel_six_face_cal.py --port COM12 --axis-map "..\data\imu_axis_map_frd.json" --out "..\data\accel_cal.json"
```

**鎽嗘斁**锛氭彁绀哄悓鏃舵樉绀烘満浣撴憜娉曞拰浼犳劅鍣ㄨ鏁帮紱闅忎究浠€涔堥『搴忥紝姣忎釜闈㈠仠绋崇害 1.5 s 鍚庤嚜鍔ㄩ噰 5 s锛?

- 鏈轰綋 **+Z 鏈濅笅** = 姝ｆ斁锛?*-Z 鏈濅笅** = 鍊掓斁
- 鏈轰綋 **+X 鏈濅笅** = 鏈哄ご鏈濅笅锛?*-X 鏈濅笅** = 鏈哄熬鏈濅笅
- 鏈轰綋 **+Y 鏈濅笅** = 鍙充晶鏈濅笅锛?*-Y 鏈濅笅** = 宸︿晶鏈濅笅

瑕佹眰锛氱數鏈烘柇寮€銆侀鎺т繚鎸佷笂閿侊紱鐢婚潰浼氭樉绀?妯悜 ax/ay 鍋忓ぇ澶氬皯"锛屾寜鎻愮ず鎽嗘鍗冲彲銆?

**杈撳嚭**锛歚..\data\accel_cal.json`銆傛枃浠堕噷鍚屾椂鏈夛細

- `calibration`锛?*浼犳劅鍣ㄥ潗鏍?*鐨勯浂鍋?姣斾緥锛堝師濮嬭鏁版墍鍦ㄥ潗鏍囩郴锛夛紱
- `calibration_frd`锛?*鏈轰綋 FRD 鍧愭爣**鐨勫弬鏁帮紙闆跺亸鎸夋槧灏勯噸鎺掑苟鍙樺彿锛屾瘮渚嬪彧閲嶆帓锛夛紱
- `axis_map` / `body_faces`锛氭湰娆＄敤鍒扮殑鏄犲皠鍜?鏈轰綋鎽嗘硶 鈫?浼犳劅鍣ㄩ潰"瀵圭収銆?

涓嶅姞 `--axis-map` 鏃讹紝闈㈠悕涓?`--face` 鎸?*浼犳劅鍣ㄩ潰**瑙ｉ噴锛堟棫鐢ㄦ硶锛夛紝鏂囦欢閲屼笉浼氭湁 FRD 鍙傛暟銆?

### FRD 鍗曢潰琛ユ祴

鏌愪竴闈㈡病閲囧ソ鏃朵笉鐢ㄥ叚闈㈤噸鏉ワ細

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
python accel_six_face_cal.py --port COM12 --axis-map "..\data\imu_axis_map_frd.json" --resume "..\data\accel_cal.json" --face=-Z --replace
```

- **`--face=-Z` 鐨勭墿鐞嗘憜娉?*锛氭満浣?**-Z 杞存湞涓?*锛屼篃灏辨槸**鍊掓斁锛堟満鑵规湞涓婏級**銆?
  闈欐鏃跺姞閫熷害璁℃祴鐨勬槸姣斿姏锛屾柟鍚戞寚鍚戜笂鏂癸紝鎵€浠ュ€掓斁瀵瑰簲 FRD 鍔犻€熷害 **+Z 鈮?+1g**锛?
  瀵瑰簲鍒颁紶鎰熷櫒璇绘暟鍒欏彇鍐充簬鏄犲皠锛堟湰鏈烘槸 az 鈮?-1g锛夈€?
- 璐熷彿闈㈠繀椤诲啓鎴?`--face=-Z`锛堢瓑鍙峰舰寮忥級锛屽啓鎴?`--face -Z` 浼氳褰撴垚閫夐」銆?
- 鍙噸閲囪繖涓€闈紝鍏朵綑浜旈潰淇濈暀鍘熷€硷紝鍚堝苟鍚庨噸鏂版眰瑙ｏ紱`--replace` 琛ㄧず鏍￠獙閫氳繃鍚庣洿鎺ヨ鐩栧師鏂囦欢锛?
  涓嶅姞鍒欏彟瀛樹竴涓柊鏂囦欢锛堝師鏂囦欢涓嶅姩锛夈€?
- 鎵撳紑涓插彛鍓嶄細鏍￠獙杈撳叆 JSON 鐨勬牸寮忋€佸瀷鍙枫€侀噺绋嬨€丩SB/g 鍜屽叚闈㈣褰曪紝涓嶅吋瀹圭洿鎺ユ姤閿欓€€鍑恒€?

---

## 3. 闄€铻轰华闈欐闆跺亸

### 3.1 鍏堝埛鍦伴潰缁存姢闀滃儚锛堟牎鍑嗕笓鐢級

鏍″噯鑴氭湰鍚冪殑鏄?**0x269A 鍘熷鍏酱甯?*锛屽綋鍓嶉鎺ф甯歌繍琛屼笉鍙戝疄鏃舵枃鏈紝涓よ€呬笉鍏煎锛?
鎵€浠ユ爣瀹氬墠蹇呴』鎹㈡垚缁存姢闀滃儚锛?

| 鐢ㄩ€?| 浜や粯闀滃儚 | 涓插彛杈撳嚭 |
|---|---|---|
| 鍏酱鏍″噯锛堟湰鑺傜洰褰曚笅鐨勪笁涓剼鏈級 | `firmware_delivery/daily/Robin_24G_Car_maint_269a.bin` | 鍙湁 0x269A 浜岃繘鍒跺抚锛岀害 100 Hz |
| 200 Hz 椋炴帶锛堟甯告棤瀹炴椂涓插彛锛?| `firmware_delivery/archive/Robin_24G_Car_flight_control.bin` | 鏃狅紱鍘嗗彶鎶ユ枃鍙敤 `--l400` 瑙ｆ瀽 |
| 鍘嗗彶 400 Hz 鑱旇皟锛堜粎鍥為€€锛?| `firmware_delivery/archive/Robin_24G_Car_rc_loop400.bin` | 鏃?L400 闀胯 |

涓や唤閮界儳鍒板簲鐢ㄥ尯 **0x4000**锛坆ootloader 0x0鈥?x3FFF 涓?0x10000 浠ヤ笂鐨?Flash 鍖哄煙閮戒笉鍔級銆?
瀹屾暣鐨勮矾寰勩€佸瓧鑺傛暟銆丼HA256銆佸綊妗ｉ暅鍍忓拰鏋勫缓妯″紡璇存槑瑙?
[`firmware_delivery/README.md`](../firmware_delivery/README.md)銆?

**娉ㄦ剰**锛氭瀯寤虹洰褰曢噷鐨勯€氱敤 `.bin` 涓庢寜妯″紡鍛藉悕鐨勬瀯寤哄壇鏈凡娓呯悊锛涢噸鏂扮紪璇戞墠浼氬啀鐢熸垚锛?
**涓嶈兘鎸夋枃浠跺悕鍒ゆ柇鐢ㄩ€?*锛岀儳褰曡浠ヤ氦浠樼洰褰曢噷鐨勬枃浠跺悕鍜?SHA256 涓哄噯銆?

缁存姢闀滃儚鐨勭壒鎬э細娌跨敤鍙版灦鍥轰欢鐨?T-3488 鍒濆鍖栵紙卤16g銆伮?000掳/s銆?00 Hz ODR銆佺墖鍐呬綆閫?SEL=3锛夛紝
鐢垫満淇濇寔鍋滆浆锛涘抚閲岀殑鍏酱鏄?*浼犳劅鍣ㄥ師鍧愭爣绯汇€佽酱鏄犲皠/鎵ｅ亸/杞欢婊ゆ尝涔嬪墠**鐨勫師濮嬭鏁帮紝
`bx/by/bz` 濉?0銆乣flags` 涔熸槸 0锛堟湭瑙ｉ攣銆佹湭鎵ｅ亸銆佹湭杞欢婊ゆ尝锛夈€?

**涓婄數椤哄簭**锛氱儳褰曞畬鎴?鈫?**鏂數閲嶆柊涓婄數**锛堜笉瑕佸彧鎸夊浣嶏紝閬垮厤娈嬬暀鐘舵€侊級鈫?绛?1 绉掕鍥轰欢瀹屾垚浼犳劅鍣ㄥ垵濮嬪寲 鈫?鍐嶈繍琛岃剼鏈€?

### 3.2 璺戞爣瀹氾紙鍙淮鎶よ繖涓€浠?JSON锛?

闆跺亸缁撴灉鍥哄畾鍐?`..\data\gyro_bias_frd.json`锛?*涓嶅彟瀛樺娴嬬増鏈?*銆?
鑴氭湰鏈韩涓嶈鐩栧悓鍚嶆枃浠讹紙瀛樺湪鏃朵細鑷姩鍔?`_1`銆乣_2` 鍚庣紑锛夛紝鎵€浠ラ噸娴嬫椂鍏堝垹鎺夋棫鏂囦欢鍐嶈窇锛?
缁撴灉浠嶇劧钀藉洖鍚屼竴涓悕瀛楋紝`data\` 涓嬪缁堝彧鏈変竴浠介浂鍋?JSON锛?

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
Remove-Item "..\data\gyro_bias_frd.json" -Force -ErrorAction SilentlyContinue
python gyro_bias_cal.py --port COM12 --axis-map "..\data\imu_axis_map_frd.json" --out "..\data\gyro_bias_frd.json"
```

鍒ょǔ 3 s 鈫?鎷熷悎 15 s 鈫?澶嶆牳 10 s锛?*澶嶆牳涓嶉€氳繃鏃惰剼鏈笉鍐欐枃浠?*锛堟鏃舵棫鏂囦欢宸插垹锛夛紝
鎺掗櫎鏅冨姩鍚庨噸璺戜竴娆″嵆鍙€?

**鎽嗘斁**锛?*鏂紑鐢垫満銆佸叧闂仴鎺у櫒**锛岄鏈烘斁妗屼笂鏉炬墜锛屽彲浠ョ◢寰€炬枩锛屽彧瑕佷笉鍔ㄣ€?
鎸?Enter 鍚庯細鍒ょǔ 3 s 鈫?鎷熷悎 15 s 鈫?澶嶆牳 10 s锛屽叏绋嬬害鍗婂垎閽燂紱鏅冨姩浼氳鎻愮ず閲嶉噰璇ユ銆?

**杈撳嚭**锛歚..\data\gyro_bias_frd.json`锛屽惈 `bias_frd_lsb` / `bias_frd_dps`銆?
鏄犲皠鐭╅樀銆侀噺绋嬩笌鐏垫晱搴︺€佷袱娈电殑甯ф暟涓庣粺璁°€佸垽瀹氶槇鍊笺€?

澶嶆牳涓嶉€氳繃锛堟畫浣欏潎鍊?>0.30 掳/s 鎴栨爣鍑嗗樊 >0.20 掳/s锛夋椂涓嶅啓鏂囦欢锛屽彧鎵撳嵃姣忚酱娈嬪樊銆?

杩欐槸**鏈涓婄數銆佹湰娆℃俯搴?*涓嬬殑闈欐闆跺亸锛涙崲鐢垫睜鎴栨俯搴﹀彉鍖栧ぇ鏃堕噸娴嬨€?

---

## 4. 涓插彛鐩戣鍣紙鍙湅鏁版嵁锛?

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
python uart_sensor_monitor.py --port COM12
```

鍔?`--no-plot --duration 60 --csv "..\data\monitor.csv"` 鍙互涓嶇敾鍥俱€佸畾鏃惰褰曘€?

### 200 Hz 椋炴帶锛堟棤瀹炴椂涓插彛閬ユ祴锛?

鏈増涓婚鎺у彧淇濈暀 5ms 鎺у埗銆佸Э鎬佷及璁°€侀仴鎺у拰瀹夊叏鐘舵€佹満锛?*姝ｅ父杩愯鏃朵笉鍐嶅彂閫?
FCQ/FCS銆丄/B 璇婃柇銆佸垎椤硅鏃舵垨涓插彛寤舵湡鎶ュ憡**銆俙FlightTelemetry` 妯″潡鍙婂叾鍙戦€?
璇婃柇瀹炵幇宸蹭粠涓婚暅鍍忛摼鎺ヤ腑绉婚櫎锛沗UserUart` 搴曞眰鎺ュ彛浠嶄繚鐣欙紝渚涘悗缁仠鏈哄鍑烘棩蹇椼€?

- 鏃犲疄鏃朵覆鍙ｅ浘锛沗--flight-control` 鍜?`--l400` 浠呬繚鐣欑粰鍘嗗彶闀滃儚鍜屾棫鎶ユ枃瑙ｆ瀽銆?
- 鍘嗗彶 `L400Q/L400S/FCQ/FCS` 琛屼粛鍙敱 `uart_sensor_monitor.py` 瑙ｆ瀽锛?
  CSV 鍒楀拰鏃ф牱鏈吋瀹规€т笉鍙橈紱涓嶈鐢ㄥ綋鍓嶄富闀滃儚鏈熷緟杩欎簺琛屻€?
- A/B 鍙版灦璇婃柇涓嶅啀闅忎富闀滃儚鎻愪緵锛涚淮鎶ゆ牎鍑嗛暅鍍忋€?x269A 鍘熷鍏酱鍗忚淇濈暀銆?
- 涓诲惊鐜粛鏄?200 Hz锛歚FlightLoop_Process` 鍒扮偣鍚庡厛鍋氶噰鏍峰墠瀹夊叏闂紝鍐嶈 IMU銆?
  鏇存柊鍥涘厓鏁般€佸弻鐜拰娣锋帶锛涘け鑱?鎸囦护瓒呮椂鍦ㄩ噰鏍峰墠鍏堟竻鍥涜矾銆?
- 鏀跺寘璺緞鍏堝鐞?`0001/0002`锛屽啀鍋氬悓鍖呯洰鏍囨崲绠楋紱`0001` 褰撳寘绔嬪嵆娓?PWM锛?
  涓嶇瓑寰呬笅涓€鎺у埗鎷嶃€傛€ュ仠/澶辫仈鍚庡繀椤绘柊鐨?`0002` 鎵嶈В閿併€?

涓婚暅鍍忛獙鏀朵笉渚濊禆涓插彛鍥撅紝鎸夋棤妗ㄧ數鏈鸿涓烘鏌ワ細绾?200 Hz銆佹璐熷亸鑸樊鍔ㄣ€?
宸︿晶涓嬮敭鎬ュ仠鍥涜矾褰掗浂銆佽В閿佸悗鍏抽仴鎺у洓璺綊闆躲€侀噸杩炲悗浠嶉攣瀹氬苟闇€閲嶆柊闀挎寜涓婇敭銆?

### TC32 缁撴瀯瀵归綈淇锛堝€欓€夛紝寰呮棤妗級

`-fpack-struct` 涓嬫妸璺ㄦā鍧楁寚閽堟帴鍙ｉ€愭垚鍛樺榻愶紝骞跺湪缂栬瘧鏈熼攣浣忓亸绉伙細

```text
s_fl 鍩哄潃锛堟甯搁暅鍍忥級 0x8416E8锛屽ぇ灏?0x108
rc       +0x00
attc     +0x20
ratec    +0x54
safety   +0x60
att      +0x68
lpf      +0xA8
gyro_rem +0xB4
rate     +0xC0
prev_acc +0xCC
	tgt_rate +0x38锛坅ttc 鍐咃級
```

TC32 鍙嶆眹缂栨牳瀵癸細`Euler_IsStill` 鏀跺埌 `s_fl+0xA8`/`s_fl+0xCC`锛?
`Euler_GyroToQ10` 鐨勪笁杞翠綑鏁颁负 `+0xB4/+0xB8/+0xBC`锛?
`RateControl_Update` 鏀跺埌 `+0x38`/`+0xC0`锛宍Euler_Update` 鏀跺埌
`att=+0x68, lpf=+0xA8`銆俙test_flight_arm_startup.c` 鍚屾椂楠岃瘉
`OnStillSample` 宸叉帴鍥炵湡瀹炲垽绋宠矾寰勶紝`ADI sm=500`锛屼笉鍐嶆槸鍏ㄩ浂璁℃暟銆?

鍊欓€夐暅鍍忓湪 `firmware_delivery/candidates/`锛屾棩甯镐氦浠樹欢鏆備笉鏇挎崲銆?

### 鏃?OTA + FlightLog锛堜换鍔′簩鍊欓€夛級

- 鏃ュ織鍖猴細`0x10000..0x1CFFF`锛?3 涓?4KiB 鎵囧尯锛涘簲鐢ㄤ粛闄愬埗鍒?`0xF000`銆?
- 璁板綍锛?6B/鏉★紝25Hz锛堟瘡 8 涓?5ms 鎷嶏級锛屾渶澶?750 鏉★紝绾?30s銆?
- 姣忔潯鍚師濮?`q[w,x,y,z]`锛坰32 Q15锛屼繚鐣?+32768锛夈€侀檧铻?Q10銆佷及璁″櫒鍔犻€熷害 mg銆?
  鍋忚埅鏉?鐩爣/绾犲亸銆佹帹鍔涖€佸洓璺?PWM銆佹爣蹇楋紱鎬ュ仠/澶辫仈鍙﹀啓浜嬩欢銆?
- 姣忔墖鍖鸿捣濮?256B 椤靛ご锛?5 涓?256B 鐗╃悊椤碉紝姣忛〉 4 鏉?56B 璁板綍锛涢〉澶?璁板綍 CRC16锛屽崟鏉″啓涓嶈法椤点€?
- 甯冨眬鐗堟湰 2锛涘惎褰曟椂鍏堝啓 baseline锛堝惎褰曞墠鍩虹嚎锛夛紝缁撴潫鍐?summary 鍜?tail锛堟敹灏剧粺璁★級锛屽鍑轰粛鍏煎 v1銆?
- 缁撴潫鍐?summary锛氫細璇濆彿銆佽捣姝€佸疄闄呮潯鏁般€佷涪鏍枫€乵ax_dt_us銆乴ate銆乻kip銆乫lash_peak_us銆乸rep_ms銆佺粨鏉熷師鍥犮€?
- 鎺夌數鏈皝鍙ｉ〉鍙敱瀵煎嚭宸ュ叿鎵弿 CRC 姝ｇ‘鐨勮褰曞苟鏍囪 recovered锛涚己椤?鏈畬鎴愭槑纭姤鍛娿€?
- 閬ユ帶鈥滄紨绀衡€濋敭 0x0004 涓婂崌娌垮惎鍔紱鍥涜矾閿佸畾銆丳WM 鍏ㄩ浂鏃朵富寰幆鎿﹂櫎鏃ュ織鍖哄苟寮€濮嬩竴瓒熻褰曘€?
- 涓嶅啀浣跨敤 BDT `LOG1` 鍚綍锛岄伩鍏嶄笂鐢甸仐鐣欏懡浠よ鎿﹂櫎銆?
- BDT 璇诲洖 `0x10000` 璧?`0xD000` 瀛楄妭锛屽鍑猴細

```powershell
# 历史工具 flight_log_export.py 已从当前树移除，保留命令仅作历史参考：python flight_log_export.py --bin .\flight_log_dump.bin --out .\flight_log.csv
```

> 鎺у埗鎷嶅彧鎶?56B 蹇収鍏?2 鏉￠槦鍒楋紱涓诲惊鐜?Service 姣忔鏈€澶氬啓涓€鏉°€侳lash 椹卞姩浠嶄細鍏充腑鏂瓑寰咃紝鍐欓〉闃诲鏃跺欢灏氭湭涓婃澘瀹炴祴锛涙帶鍒?鎬ュ仠浼樺厛锛?
> 涓嶅仛椋炶涓?UART 瀵煎嚭銆?

### 閬ユ帶鈥滄紨绀衡€濋敭寮€濮嬭褰?

- 瀹炰綋浣嶇疆锛氶仴鎺ф柟鍚戦敭涓婃帓绗笁涓紝涓濆嵃 **鈥滄紨绀衡€?*锛屼綅浜庘€滃彸鈥濆拰鈥淜7鈥濅箣闂淬€?
- 閬ユ帶鐭寜鍙戦€?`RfSendKey_StuntShow=0x0004`锛涜溅绔彧鎺ュ彈鏈夋晥鏂板寘鐨勪笂鍗囨部銆?
- 閬ユ帶 `KeyFuncHandler` 宸叉敼涓鸿瘑鍒嚭鏈夋晥閿€煎悗鎵嶅惎鍔ㄩ噸澶嶅彂閫侊紝鏈槧灏勯敭涓嶄細閲嶅彂涓婁竴娆￠敭鍊笺€?
- 鍗曠嫭閬ユ帶鍊欓€夛細`candidates/Robin_24G_Remote_logkey.bin`锛?9880 瀛楄妭锛?
  SHA256 `C11CD83F5D19AFE5289DE60561A4D338B5290BB64974B407EA9C57596DE96F09`锛岀儳 `0x0`銆?
- **涓嶅啀浣跨敤 BDT `LOG1` 鍚綍**锛涢伩鍏嶄笂鐢甸仐鐣欏懡浠よ鎿﹂櫎銆?
- 闇€瑕佸疄鐗╂姄鍖呯‘璁も€滄紨绀衡€濋敭纭疄鍙?0x0004锛涘師鐞嗗浘/閿〃鏄犲皠瑙?`UserKeyboard.h`銆?

### 鍚綍鍓嶅熀绾夸笌褰曞埗娈?

姝ｅ父鏃ュ織闀滃儚鐨勯獙鏀堕『搴忥細

1. 涓婄數鍚庝繚鎸侀攣瀹氾紝闈欑疆 30 绉掞紝涓嶆寜 K3锛?
2. 鐭寜 K3 鍚綍锛?
3. 褰曞埗 30 绉掓垨鎬ュ仠锛?
4. BDT 璇诲洖 `0x10000` 璧?`0xD000`銆?

鍚綍鏃跺厛鎶婁笂鐢靛埌 K3 涔嬮棿鐨勬帶鍒惰妭鎷嶅啓鎴?`baseline` 璁板綍锛屼箣鍚庢墠鏄綍鍒舵牱鏈紱
`summary`/`tail` 缁欏嚭褰曞埗娈电粺璁°€傚洜姝ゅ湪鍚屼竴浠?BDT 鏁版嵁閲屽彲浠ュ悓鏃剁湅鍒?
鈥滄棩蹇楀叧闂紙闈欑疆锛夊熀绾库€濆拰鈥滄棩蹇楀紑鍚紙褰曞埗锛夋鈥濄€俙baseline`/`summary`/`tail`
閮芥槸璁板綍绫诲瀷锛屼笉鏄彟涓€涓覆鍙ｅ崗璁€?

### Flash 闃诲涓?XIP 鏍告煡

- `flash_mspi_write_ram()` 鍦ㄥ啓/绛夊緟鏈熼棿 `irq_disable()`锛宍flash_wait_done()` 蹇欑瓑鍒?
  `flash_page_program()` 瀹屾垚锛涜法 256B 椤典細鎷嗘垚澶氭鍐欙紝姣忔閮戒細閲嶆柊鍏充腑鏂€?
- 鏈増姣忔墖鍖鸿捣濮?256B 椤靛ご锛岄殢鍚?15 涓?256B 鐗╃悊椤碉紱姣忛〉鍥哄畾 4 鏉?56B 璁板綍锛?
  璁板綍璧风偣鍙細鏄〉鍐?0/56/112/168锛屽崟鏉″啓鍏ヤ笉鍐嶈法鐗╃悊椤点€?
- 鍐欑紦鍐插湪 RAM 鏍堜笂锛屾弧瓒?XIP 涓嬧€滃啓鏁版嵁涓嶈兘浣嶄簬 Flash鈥濈殑闄愬埗銆?
- 鏈嶅姟璺緞浠呭湪璺濅笅涓€鎺у埗鎷嶅ぇ浜庡崐涓懆鏈燂紙2.5ms锛夋椂鎻愪氦涓€鏉″啓鍏ワ紱浣欓噺涓嶈冻寤舵湡锛?
  闃熷垪 2 鏉℃弧鍒欎涪鏍疯鏁般€傛€ュ仠/澶辫仈娓?PWM 涓嶇粡杩囪棰勭畻銆?
- 鏅€氳褰曘€佸仠鏈轰簨浠躲€乻ummary銆乼ail銆佹墖鍖哄皝鍙ｆ媶鎴愮嫭绔嬫楠わ紱姣忔 `FlightLog_Service` 鏈€澶氫竴娆＄墿鐞嗙紪绋嬶紝涓诲惊鐜瘡杞噸鏂版鏌ラ绠椼€?
- 鍗曟闃诲瀹炴祴鐪嬫棩蹇?summary 鐨?`flash_peak_us`锛涙渶澶у叧涓柇鏃堕棿鐢?GPIO 鍦?
  `flash_write_page()` 鍓嶅悗缈昏浆锛岀ず娉㈠櫒閲忛珮鐢靛钩瀹藉害锛屾垨鐩存帴鐪?`flash_peak_us`
  锛坄clock_time()` 鍦ㄩ┍鍔ㄥ唴涔熻蛋瀹氭椂鍣級銆俙summary` 鍙﹀惈 `prep_ms`銆乣max_dt_us`銆?
  `late`銆乣skips`銆乣dropped`銆傛病鏈変笂鏉挎暟鎹墠涓嶈兘瀹ｇО 5ms 宸叉弧瓒炽€?

### 鏃ュ織鏃跺簭娴嬮噺锛堣皟璇曞€欓€夛級

`candidates/Robin_24G_Car_flight_log_debug.bin`锛?3844 瀛楄妭锛?
SHA256 `AE8C58EA4E2C154E4190B383930F916E1E8C9E0CEF5BC4AF17EFF556A1ED713A`锛?
鍚屾椂鍚敤 FlightLog 鍜?`C_FLIGHT_ARM_DEBUG`銆侴UI 姣忕棰濆鏀讹細

```text
ADT t=... dm=<鎺у埗鎷嶉棿闅斿嘲鍊糾s> sk=<璺虫媿鏁? ld=<鏃ュ織涓㈡牱鏁?
```

CSV 瀵瑰簲 `ctrl_dt_max_ms / ctrl_skips / log_drops`銆傛棤妗ㄦ椂鐢ㄧ幇鏈?
`--arm-debug` GUI 璺?30 绉掍互涓婏紝璁板綍 `dm` 鏈€澶у€笺€乣sk` 鎬昏鍜?`ld` 鎬昏銆?
璇ラ暅鍍忔湁 UART 璇婃柇锛屼笉鑳界敤浜庢寮忛琛岋紱姝ｅ紡闈欓粯鐗堜粛鏄?`..._log.bin`銆?

### 涓撶敤瑙ｉ攣璇婃柇锛?-arm-debug锛?

璇婃柇闀滃儚鍗曠嫭鏋勫缓锛屾寮忛暅鍍忎粛闈欓粯锛?

```powershell
# 鍦?subdir.mk 鐨勭紪璇戣鍔犲叆 -DC_FLIGHT_ARM_DEBUG=1 鍚庨噸鏂?make
# 浜х墿锛歊obin_24G_Car_flight_arm_debug.bin锛岀儳 0x4000
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
python uart_sensor_monitor.py --port COM12 --arm-debug --duration 60 --csv "..\data\arm_debug.csv"
```

榛樿鎵撳紑 GUI锛沗--no-plot` 鏄帶鍒跺彴澶囩敤銆傜獥鍙ｅ洓鍧楀浐瀹氶『搴忥細

1. IMU 涓庡Э鎬侊細鍒濆鍖栬繑鍥炵爜銆侀潤缃绉掋€佸Э鎬佸氨缁€丳WM 鍒濆鍖栵紱
2. 閬ユ帶涓庢寜閿細鏀跺寘/鏈夋晥鎽囨潌/蹇冭烦/鏄惁鏀跺埌 0002/灏濊瘯娆℃暟锛?
3. 瑙ｉ攣缁撴灉锛氭瘡娆?0002 鐨勫師濮嬫补闂ㄣ€佹槧灏勫洓杞淬€佸悇闂ㄩ檺銆佹帴鍙?鎷掔粷鍘熷洜锛?
4. 鍥涜矾 PWM锛氭爣涓衡€淧WM 鎸囦护鈥濓紝瀹為檯杞姩鐢卞彴鏋惰瀵熴€?

鏉跨鍗忚锛堟瘡琛?鈮?60 瀛楄妭锛夛細

```text
ADB t=... st=.. rb=.. still=... att=... pwm=...
ADS t=... st=.. still=.. att=.. pwm=.. rx=.. vld=.. hb=.. e2=.. n=.. arm=.. x=.. drop=..
ADI t=... ok=.. f=.. sm=.. b=.. bn=.. bg=.. bj=.. bp=.. bi=..
ADU t=... n=.. rt=.... cmd=t/y/p/r pkt=.. low=.. ctr=.. att=.. lk=.. ok=.. why=...
ADG t=... n=.. a=xxxx/xxxx/xxxx g=xxxx/xxxx/xxxx
ADO t=... n=.. up=.. ctrl=.. arm=.. x=.. pwm=fff/fff/fff/fff
ADL t=... n=.. x=.. pwm=fff/fff/fff/fff
ADE t=... n=.. x=5 pwm=fff/fff/fff/fff
```

- `ADB st` 鏄?`t3488_bench_init` 鐨勭湡瀹炶繑鍥炵爜锛宍rb` 鏄?lpf 鍥炶锛?
- `ADI` 姣忕缁熻锛歚ok/f` 鍏酱璇诲彇鎴愬姛/澶辫触锛宍sm` 鏈€闀胯繛缁潤缃绉掞紝
  `b` 鏈€杩戜竴娆℃墦鏂師鍥狅紱`bn/bg/bj/bp/bi` 鍒嗗埆绱妯￠暱瓒婄晫銆侀檧铻鸿秴闄愩€?
  鐩搁偦璺冲彉銆侀噰鏍烽暱闂撮殧銆?00ms 鍚庡Э鎬佸垵濮嬪寲澶辫触锛?
- 鎷掔粷灏濊瘯棰濆鍙?`ADG`锛宍a/g` 鏄綋鏃朵笁杞村姞閫熷害锛坢g锛夊拰瑙掗€熷害锛圦10锛夌殑鏈夌鍙?16 浣嶅崄鍏繘鍒讹紱
- 闄ゆ柊澧炶瘖鏂锛屾牎鍑嗗€笺€乣Euler_IsStill` 鍒ょǔ闃堝€煎拰鎵€鏈夎В閿佹潯浠舵湭鏀广€?

`why` 鍏蜂綋涓?`pkt/estop/thr/roll/pitch/yaw/att/link`锛汫UI 浼氱炕璇戞垚
鈥滄补闂ㄨ繃楂橈紙-180锛岃姹?鈮?-250锛夆€濈瓑涓枃銆侰SV 鍚屾椂鍐欐澘绔椂闂淬€佷富鏈烘椂闂淬€?
灏濊瘯缂栧彿銆佽瘖鏂瓧娈靛拰鍘熷琛屻€俇ART 蹇欐椂鏉跨闃熷垪淇濈暀锛屼笅涓€涓诲惊鐜噸璇曘€?

### 宸︿晶涓?涓嬮敭鍘熷鏀跺寘鎶撳彇

1. 鐢垫満鏂紑锛岀儳 `Robin_24G_Car_rc_loop400_keycap.bin`锛涜闀滃儚涓嶅垵濮嬪寲鐢垫満 PWM銆?
2. 鎵撳紑涓插彛鐩戣鍣紙`--flight-control --no-plot`锛夛紝鍏堥暱鎸夊乏渚т笂閿€佸啀鐭寜宸︿晶涓嬮敭锛?
   涓ゆ闂撮殧 1s 浠ヤ笂銆?
3. 鎺у埗鍙板嚭鐜?`[鎸夐敭] L400K ...`锛屽悓鏃跺啓鍏?`<缁熻 CSV>.diag.txt`銆?
4. 鎶婂乏渚т笂閿殑鎸変笅銆佷繚鎸併€佹澗寮€涓夎锛堝寘鎷?`key=0000` 鐨勯噴鏀捐锛夌暀妗ｏ紱
   宸︿晶涓嬮敭鍚屾牱鐣欐。銆?

宸插疄娴嬬‘璁わ細`0002` 鏄В閿佺煭浜嬩欢锛宍0001` 鏄€ュ仠鐭簨浠讹紝鑴夊啿绾?200ms銆?
姝ｅ父闀滃儚宸叉寜浜嬩欢娌垮鐞嗭紱鎶撳寘闀滃儚淇濈暀锛岀敤浜庝互鍚庡鏍稿師濮嬪瓧鑺傘€?

### 鏃犳〃鍙版灦鐢垫満楠屾敹

1. **涓婄數閿佸畾**锛氭棤涓插彛鍙湅锛岀洿鎺ョ敤鏃犳〃鐢垫満纭鍥涜矾涓嶈浆锛涙湭瑙ｉ攣鍓嶆帹娌归棬鏃犺緭鍑恒€?
2. **瑙ｉ攣**锛氭补闂ㄤ綆浣嶃€佷笁杞村洖涓€佸Э鎬佸氨缁€侀摼璺湁鏁堟椂锛岄暱鎸変竴娆″乏渚т笂閿紱
   鍥涜矾搴旇繘鍏ヤ綆閫熻繍杞紙45..400 鑼冨洿锛夈€傝剦鍐插唴閲嶅鍖呬笉鑳介€犳垚浜屾鍔ㄤ綔锛?
   鏉′欢涓嶆弧瓒虫椂涓婇敭搴旇涓㈠純锛屾澗寮€鍚庨噸鏂伴暱鎸夋柊鐨?`0002` 鎵嶅彲鑳借В閿併€?
3. **鎬ュ仠**锛氱煭鎸変竴娆″乏渚т笅閿紝鍥涜矾蹇呴』绔嬪嵆鍋滆浆锛涗笅閿寜浣忔湡闂撮暱鎸変笂閿笉寰楄В閿侊紝
   鏉惧紑涓嬮敭鍚庝篃蹇呴』閲嶆柊闀挎寜涓婇敭浜х敓鏂扮殑 `0002`銆?
4. **澶辫仈**锛氳В閿佸悗鍏抽仴鎺у櫒锛屾寚浠?閾捐矾瓒呮椂鍚庡洓璺繀椤诲仠杞紱閲嶅紑閬ユ帶鍣ㄥ悗浠嶉攣瀹氾紝
   蹇呴』閲嶆柊闀挎寜宸︿晶涓婇敭浜х敓鏂扮殑 `0002` 鎵嶈兘瑙ｉ攣銆?
5. **濮挎€佸紓甯?*锛氫笂鐢垫檭鍔ㄦ垨鏂紑 IMU锛屽洓璺簲淇濇寔/鍥炲埌鍋滆浆锛涙仮澶嶅Э鎬佸悗浠嶉渶鏂扮殑
   `0002`銆?
6. **涓夎酱鍙嶅悜**锛氭棤妗ㄥ浐瀹氭満鏋讹紝娌归棬淇濇寔浣庝綅/鐣ラ珮锛屽垎鍒墦妯粴銆佷刊浠般€佸亸鑸紝
   瑙傚療鍥涜矾杞€熷樊鍔ㄦ柟鍚戯紱鍙嶅悜鎷ㄦ潌搴斿畬鍏ㄧ浉鍙嶃€?
7. **鐢垫満缂栧彿/杞悜**锛氭寜鍓?LF/PWM1銆佸悗=LB/PWM3銆佸乏=RB/PWM0銆佸彸=RF/PWM2
   瀵圭収 V12锛涚‘璁よ浆鍚戜笌妗ㄧ殑 CW/CCW 瑕佹眰涓€鑷淬€備换浣曚竴椤逛笉绗﹀厛涓嶈瑁呮〃銆?

- 褰撳墠涓昏仈璋冮暅鍍忥細
  `telink_b85m_platform_src1015\project\tlsr_tc32\tc122x\Robin_24G_Car_Flash\Robin_24G_Car_flight_control.bin`锛?
  28500 瀛楄妭锛孲HA256 `AA3D53590D2C366EE203B9840207ABCA4E434E5281C77A72FB9F4C59AFEEAB60`锛?
  鐑?0x4000銆俙0x4000 + 28500 = 0xAF54 <= 0xF000`锛屽簲鐢ㄥ尯鍓╀綑 16556 瀛楄妭銆?
- 涓撶敤瑙ｉ攣璇婃柇闀滃儚锛圕_FLIGHT_ARM_DEBUG=1锛屼笉鏀规寮忎欢锛夛細
  `firmware_delivery/archive/Robin_24G_Car_flight_arm_debug.bin`锛?
  33876 瀛楄妭锛孲HA256 `DFDBE4E4C6888388EAC037DF88333A55E796A7C054A80C2C045A2705458A3955`锛?
  鐑?0x4000锛屽簲鐢ㄥ尯鍓╀綑 11180 瀛楄妭銆?
- 瀵归綈淇鍊欓€夛紙寰呮棤妗級锛?
  - `archive/Robin_24G_Car_flight_control_alignfix.bin`锛?4900 瀛楄妭锛?
    SHA256 `008FB301A43782E1F74046C755FC8D942229C6468D68F18057C5E73AF8449087`锛?
  - `archive/Robin_24G_Car_flight_arm_debug_alignfix.bin`锛?0452 瀛楄妭锛?
    SHA256 `1FA9323EF35333E201C87A32E4AE6B00F87508C0CC725FFE93BDA10817A1E189`銆?
  - 涓よ€呭潎鐑?0x4000锛涙棩甯?`AA3D...` 浠舵湭鏇挎崲銆?
- 浠诲姟浜屾棤 OTA + 鏃ュ織鍊欓€夛細
  - `candidates/Robin_24G_Bootloader_no_ota.bin`锛?844 瀛楄妭锛?
    SHA256 `4BA1B269A24779D664360B1F405374975241E86E7D90291CB904EBB41D014096`锛岀儳 0x0锛?
  - `candidates/Robin_24G_Car_flight_control_log.bin`锛?7636 瀛楄妭锛?
    SHA256 `989AA5573CE4DE210278096E630AEBB11B88CA054F780D7B9F1BDA6071F33562`锛岀儳 0x4000銆?
- 鍚岄€夐」绉婚櫎鍓嶅悗瀵规瘮锛?

  ```text
  椤?         绉婚櫎鍓?     绉婚櫎鍚?     鐪佷笅
  .bin        42612       28500       14112
  .text       42088       27976       14112
  .data       440         440         0
  .bss        2070        1246        824
  ```

  鏈潵鏃ュ織鍊欓€変负鍘?OTA 鏆傚瓨鍖?`0x10000鈥?x1BFFF`锛?8KB锛?2 鎵囧尯锛夊拰
  `0x1C000鈥?x1CFFF`锛?KB 鏍囪鎵囧尯锛夛紝鏈疆涓嶆敼鍒嗗尯/涓嶅啓鏃ュ織銆?
- 鎷嗗垎鍓嶅洖閫€浠?`firmware_delivery/archive/Robin_24G_Car_flight_control_b3cb56f.bin`
  锛?5108 / `F8607D15鈥锛変粎浣滃洖閫€锛屼笉鍐嶄綔涓哄綋鍓嶈仈璋冮暅鍍忋€?
- 涓婁竴鐗堣皟搴︽祴璇曢暅鍍?`_sched.bin` 缁х画淇濈暀锛?6644 / `CAFEAC6C鈥锛夈€?
- 宸︿晶涓?涓嬮敭鍘熷鎶撳寘闀滃儚锛堟棤 PWM锛屼粎鍙版灦锛夛細
  `Robin_24G_Car_rc_loop400_keycap.bin`锛?7076 瀛楄妭锛?
  SHA256 `4571D27456AAD9A86D231243484EB3043B75C58CD882613B46E5FFD1E7D13DDF`锛夈€?

- 鏋勫缓鐩綍琚?`.gitignore` 蹇界暐锛屾柊澧炵殑 7 涓鎺?.c 闇€瑕佺敤鑴氭湰鍐欏叆鐢熸垚娓呭崟锛?

  ```powershell
  Set-Location "E:\娉℃搏绾搁鏈篭code"
  python tools\patch_flight_build.py `
    "telink_b85m_platform_src1015\project\tlsr_tc32\tc122x\Robin_24G_Car_Flash\vendor\Robin_24G_Car\subdir.mk"
  # 鍦?subdir.mk 鐨?UserRxdFunc.c 缂栬瘧琛屽姞鍏?-DC_FLIGHT_CONTROL_EN=1 鍚庯細
  mingw32-make clean
  mingw32-make all
  ```

  鎶撳寘鏋勫缓鍐嶅姞 `-DC_L400_KEY_CAPTURE=1`锛涙柊鍏ュ彛鍙敤 `C_FLIGHT_CONTROL_EN`锛?
  鏃?`C_RC_LOOP_400_EN` 浠呬綔鍏煎鍒悕銆?
- 鏈€缁?`.bin` 鎵撳寘闂細`make all` 鐨?post-build 鍏堣窇
  `tools/check_bin_size.py ... --limit 45056`锛岃秴闄愰潪闆堕€€鍑恒€佸仠姝㈠悗缁彂甯冿紱
  鍙戝竷浜や粯鍓湰鐢細

  ```powershell
  python tools\package_flight_control.py `
    "telink_b85m_platform_src1015\project\tlsr_tc32\tc122x\Robin_24G_Car_Flash\Robin_24G_Car_flight_control.bin" `
    "firmware_delivery\archive\Robin_24G_Car_flight_control.bin"
  ```

  瓒呴檺鎴栬緭鍏ョ己澶辨椂杩斿洖闈為浂锛屼笖涓嶅垱寤?瑕嗙洊浜や粯鏂囦欢銆?

**宸茶窇鐨勪富鏈哄洖褰?*

- 鍋忚埅/淇话绗﹀彿銆?00 ms 0002 閲嶅鍖?鏃犳晥鍖呫€?001 浼樺厛涓庨噸鏂拌В閿?
  锛坄test_l400_motor.c`锛岄摼鎺?`MotorMixer.c` + `FlightSafety.c`锛夛紱
- RcInput 鏄犲皠/蹇冭烦/200 ms/500 ms 瓒呮椂銆佸鐜亸鑸洿閫氥€佸唴鐜?P
  锛坄test_flight_modules.c`锛夛紱
- 鐪熷疄 `FlightLoop_OnRcPacket`/`FlightLoop_PreSampleSafety`锛?001 鍏堟竻 PWM锛?
  鐩爣濮挎€佹崲绠椾笉鍦ㄦ€ュ仠鍖呮墽琛岋紱澶辫仈/鎸囦护瓒呮椂鍦ㄩ噰鏍峰墠娓?PWM锛坄test_flight_order.c`锛夛紱
- 鐪熷疄鍚姩璺緞锛氶潤缃?鈭?0/0/鈭?010mg 婊?500ms 鍚?`att.ready`锛屽啀閫佸悎娉曚綆娌归棬
  `0002` 鑳借В閿侊紙`test_flight_startup.c`锛岄摼鎺ョ湡瀹?UserEuler锛夛紱
- 璇婃柇鍗忚锛欰DB/ADS/ADI/ADU/ADG/ADO/ADL/ADE銆佽闀?鈮?59銆乁ART 蹇欓噸璇?
  锛坄test_flight_arm_debug.c`锛岄摼鎺ョ湡瀹?FlightArmDebug.c锛夛紱
- GUI/CSV 浜旂鐘舵€侊細IMU 澶辫触銆佹棤 0002銆佹补闂ㄦ嫆缁濄€佽В閿佸悗閿佸洖銆佹甯?PWM
  锛坄python test_arm_debug_monitor.py`锛? 椤癸級锛?
- b3cb56f 鍙傝€冨叕寮忓鐓э細240 涓鏌ョ偣锛屾补闂?鍥涜矾娣锋帶/姝ｈ礋宸姩/闄愬箙/
  鏁呴殰鍚庨噸鏂拌В閿佸畬鍏ㄤ竴鑷达紙`test_flight_compat.c`锛夛紱
- 璇婃柇鍚姩锛歚ADB/ADI` 鐪熷疄鍙戦€侊紝`ADI sm=500`锛岃瘉鏄?`OnStillSample` 宸叉帴鍥?
  锛坄test_flight_arm_startup.c`锛夛紱
- `0x4000 + bin <= 0xF000` 鎵撳寘闂細瓒呴檺杩斿洖闈為浂涓斾笉瑕嗙洊鏃т氦浠樹欢
  锛坄test_package_bin.py`锛夛紱
- 25 椤圭洃瑙嗗櫒瑙ｆ瀽/妯℃嫙/鏃ф姤鏂囧吋瀹癸紱鍥涘厓鏁般€佺Н鍒嗛櫎浣欏洖褰掋€?

**寰呭仛鐨勪笂鏉挎棤妗ㄩ獙鏀?*

1. 5ms 鑺傛媿鐢辫皟璇曞櫒/鏋勫缓璋冨害纭锛屼笉渚濊禆涓插彛锛涙棤瀹炴椂涓插彛鍥惧睘棰勬湡锛?
2. 姝?璐熷亸鑸椂 `宸?鍙砢 涓?`鍓?鍚巂 鐨勫ぇ灏忓叧绯绘纭紱
3. 宸︿晶涓嬮敭鐭寜鍚庡洓璺┈涓婁负 0锛?
4. 瑙ｉ攣鍚庡叧閬ユ帶鍣紝鍥涜矾鍥?0锛?
5. 閲嶆柊杩炴帴鍚庝粛閿佸畾锛屽繀椤婚噸鏂伴暱鎸夊乏渚т笂閿骇鐢熸柊鐨?`0002` 鎵嶈В閿併€?

- 鍘嗗彶鎶ユ枃瑙ｆ瀽鑷祴锛歚python test_l400_monitor.py`锛?5 椤癸紝瑕嗙洊鏃?
  `L400Q/L400S` 鍜屾浘鐢ㄨ繃鐨?`FCQ/FCS`锛夛紱褰撳墠涓婚鎺т笉鍐嶈緭鍑鸿繖浜涜銆?
- 鍥涘厓鏁板紓甯告洿鏂板洖褰掞紙涓绘満渚э紝涓嶇儳鏉匡級锛?

  ```powershell
  gcc -std=c99 -O2 -I..\telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car `
      test_euler_normalize.c `
      ..\telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car\UserEuler.c `
      -o ..\data\test_euler_normalize.exe
  ..\data\test_euler_normalize.exe
  ```

  瑕嗙洊姝ｅ父 2.5ms 杩炵画鏇存柊銆?0ms 闀块棿闅旀嫆缁濄€佸紓甯稿悗鎭㈠銆?0ms 澶у崟姝ユ嫆缁濄€?
  鎹熷潖鍥涘厓鏁版嫆缁濓紱寮傚父鏃跺繀椤昏繑鍥炲け璐ヤ笖鍥涘厓鏁颁繚鎸佷笉鍙樸€?

- 绉垎闄や綑浼樺寲楠岃瘉锛堜富鏈轰晶锛屾棫/鏂板悇缂栬瘧涓€娆″苟閫愬瓧鑺傛瘮杈冭緭鍑猴級锛?

  ```powershell
  $gcc = "D:\app\Visual Studio Code2025\c\MinGW\bin\gcc.exe"
  $inc = "-I..\telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car"
  $src = "..\telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car\UserEuler.c"
  & $gcc -std=c99 -O2 -fno-builtin -DC_EULER_DIV_OPT=0 $inc test_euler_div.c $src -o ..\data\euler_div_base.exe
  & $gcc -std=c99 -O2 -fno-builtin -DC_EULER_DIV_OPT=1 $inc test_euler_div.c $src -o ..\data\euler_div_opt.exe
  ..\data\euler_div_base.exe > ..\data\euler_div_base.out
  ..\data\euler_div_opt.exe > ..\data\euler_div_opt.out
  fc.exe /b ..\data\euler_div_base.out ..\data\euler_div_opt.out
  ```

  杈撳嚭閫愬瓧鑺備竴鑷达紱姝ｈ礋鏁存暟闄や綑鍏紡鍚屾椂鎵?`INT_MIN/INT_MAX` 闄勮繎鍜?
  `-35000..35000` 鐨勭偣銆俙C_EULER_DIV_OPT=1` 鐨?TC32 鐩爣鏂囦欢涓嶅啀寮曠敤
  `__modsi3`锛屽彧淇濈暀 `__divsi3`锛宼ext 灏?28 瀛楄妭銆?

- 鐢垫満娣锋帶/鎬ュ仠鍥炲綊锛堜富鏈轰晶锛夛細

  ```powershell
  gcc -std=c99 -O2 -fno-builtin -I..\telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car `
      test_l400_motor.c -o ..\data\test_l400_motor.exe
  ..\data\test_l400_motor.exe
  ```

  瑕嗙洊鏈哄ご鎶珮鏃?`鍚?> 鍓峘锛堝皬淇″彿鍜岄檺骞呭悗閮芥垚绔嬶級銆佹鍋忚埅鏃?
  `宸?鍙?> 鍓?鍚巂 / 璐熷亸鑸弽杩囨潵锛堝悓鏍疯鐩栭檺骞咃級锛?00ms 鐨?0002
  鑴夊啿鍙鐞嗕竴娆°€侀噸澶嶅寘涓嶉噸澶嶈В閿併€佹棤鏁堟憞鏉嗗寘鐨?0002 琚涪寮冿紝
  浠ュ強 0001 鎬ュ仠浼樺厛銆佹€ュ仠/澶辫仈鍚庡繀椤绘柊鐨?0002 鎵嶉噸鏂拌В閿併€?

- A/B 鐘舵€佹満鍥炲綊锛堜富鏈轰晶锛夛細

  ```powershell
  gcc -std=c99 -O2 -I..\telink_b85m_platform_src1015\demo\vendor\Robin_24G_Car `
      test_l400_diag.c -o ..\data\test_l400_diag.exe
  ..\data\test_l400_diag.exe
  ```

  瑕嗙洊杩炵画鏈夋晥婊?2s 鎵嶈繘 A銆丄/B 鍚?10s銆佸け鏁堝悗閲嶆柊璁℃椂銆丄/B 鎺夐摼涓
  淇濈暀宸插畬鎴愰樁娈?鍘熷洜锛屼互鍙?UART 蹇欏悗 A/B 涓よ浠嶈兘鎸夊簭鍙戝嚭銆?

- 鏃?7d01167 鍗佽繘鍒舵牸寮忓凡鍦?COM12 瀹炴満鎶撳彇楠岃瘉锛涙柊鍗佸叚杩涘埗/鎺у埗鍣ㄥ瓧娈?
  宸茬敱妯℃嫙婧愩€佽В鏋愬拰 CSV 娴嬭瘯瑕嗙洊锛屽疄鏈烘帶鍒跺櫒楠屾敹闇€鐑у綍 `Robin_24G_Car_flight_control.bin` 鍚庡啀閲囬泦銆?

### 鍙版灦濮挎€佸浐浠讹紙鏂囨湰鍗忚锛?-attitude锛?

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
python uart_sensor_monitor.py --port COM12 --attitude --duration 120 --csv "..\data\att.csv"
```

- `--attitude` 鎸夊浐浠剁殑 `ATT ...` / `STA ...` 鏂囨湰琛岃В鏋愶紙r/p/y 宸茬粡鏄害锛夛紝
  鐢绘í婊氥€佷刊浠般€佺浉瀵瑰亸鑸笁鏉℃洸绾匡紝鐘舵€佹爮鍚屾椂鏄剧ず鏈€鏂颁笁涓搴︿笌鍥轰欢鐘舵€?
  锛圓TT init / wait still / ready / 鍒濆鍖栧け璐ワ級锛?
- 鐘舵€佹爮杩樻樉绀烘渶鏂颁竴鏉?STA 鐨勬湁鏁堝抚鏁般€佽澶辫触銆侀暱闂存柇涓?dt/rd/up 鑰楁椂锛?
- 濮挎€佹牱鏈瓨 `att.csv`锛岀粺璁″瓨 `att_stats.csv`锛屽垎椤硅鏃讹紙鍥涚被鎷嶇殑鎷嶆暟/鏈€澶ц€楁椂/瓒呮湡
  娆℃暟锛屾潵鑷浐浠剁殑 `STA2` 琛岋級瀛?`att_cat.csv`锛屼袱鍒嗛挓闈欑疆楠屾敹鐩存帴鐪嬭繖涓変釜鏂囦欢锛?
- 涓嶅姞鏂囨湰妯″紡鍙傛暟鏃讹紝浠嶆槸鍘熸潵鐨?0x269A / 0x269B 浜岃繘鍒跺抚妯″紡锛岃涓哄拰鍙傛暟涓嶅彉銆?

### 涓夌妯″紡瀵圭収

| 鐑у綍闀滃儚 | 鐩戣鍣ㄥ弬鏁?| 鍥惧舰鍐呭 |
|---|---|---|
| 200 Hz 椋炴帶鑱旇皟鐗堬紙褰撳墠锛?| `--flight-control` | g / c 涓夎酱瑙掗€熷害锛屽崟浣?掳/s |
| 鍘嗗彶濮挎€佺増锛堝綊妗ｏ級 | `--attitude` | 妯粴 / 淇话 / 鐩稿鍋忚埅锛屽崟浣?掳 |
| 鍏酱鏍″噯缁存姢鐗?| 涓嶅姞鏂囨湰鍙傛暟锛堥粯璁や簩杩涘埗甯э級 | 鍔犻€熷害 g / 闄€铻?dps |

闀滃儚璺緞銆丼HA256 涓庣儳褰曞湴鍧€瑙?[`firmware_delivery/README.md`](../firmware_delivery/README.md)锛?
**褰撳墠浜や粯闀滃儚涓?200 Hz 椋炴帶鑱旇皟鐗堬紱`--l400` 浠嶄綔涓哄吋瀹瑰埆鍚嶅彲鐢ㄣ€?*

---

## 5. 姘斿帇璁★紙鍚庣画锛?

鏈疆涓嶆彁渚涙皵鍘嬭鑴氭湰銆傚悗缁泦鎴愬埌楂樺害浼拌闃舵鏃跺啀鍋氫袱浠朵簨锛?
**璧烽鍓嶇疆闆?*锛堝湴闈㈤潤缃彇褰撳墠姘斿帇浣滃熀鍑嗭級鍜?*宸茬煡楂樺害宸獙璇?*锛堝湪妤兼/鍗囬檷鍙扮瓑
宸茬煡楂樺樊澶勫姣旀皵鍘嬮珮搴︿笌鐪熷疄楂樺害锛夈€?

---

## 6. 鍗曚綅涓庡潗鏍囩害瀹?

| 椤?| 绾﹀畾 |
|---|---|
| 鏈轰綋绯?| FRD锛?X 鍓嶃€?Y 鍙炽€?Z 涓嬶紙鍙虫墜绯伙級 |
| 鍔犻€熷害 | 卤16g锛?*2048 LSB/g**锛?g 鎸夋湰鍦伴噸鍔涚害 9.788 m/s虏锛堜笌鏍囧噯鍊煎樊 0.19%锛屽彲蹇界暐锛?|
| 闄€铻?| 卤2000 dps锛?*16.4 LSB/dps**锛? LSB 鈮?0.0010641 rad/s |
| 鑱旇皟 g/c | 鍥轰欢閲屾槸 Q10 rad/s锛涗笂浣嶆満鎸?`掳/s = Q10 脳 180/蟺 梅 1024` 鎹㈢畻锛屽彧鍦ㄧ晫闈?CSV 鏄剧ず锛?*涓嶆槸娆ф媺瑙?* |
| 鍥轰欢鎺ュ叆 | 鍏堟槧灏勫埌 FRD锛屽啀鎵?FRD 闆跺亸锛屾渶鍚庢崲绠楋細`omega = (R路g - bias_frd) * 0.0010641` |
