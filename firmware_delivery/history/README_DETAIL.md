> 历史说明。当前固件入口见 `../README.md`；本文件的旧路径已按新目录修正，
> 已退役文件给出可验证的 Git 恢复引用。

> 鍘嗗彶璇︾粏璇存槑銆傚綋鍓嶇儳褰曞叆鍙ｃ€佹牎楠屽懡浠ゅ拰鏃т欢浣嶇疆浠?`README.md` / `INVENTORY.md` 涓哄噯銆?

# Robin_24G_Car 鐑у綍闀滃儚浜や粯璇存槑

鏈洰褰曞彧鏀?*瀹為檯鍙儳褰曠殑闀滃儚鍓湰**鍜屾竻鍗曪紱鏋勫缓鐩綍閲岀殑鍚屽悕鏂囦欢鏄紪璇戜骇鐗╋紝涓嶄綔涓轰氦浠樹緷鎹€?
鎵€鏈?Car 搴旂敤闀滃儚閮界儳鍒?**0x4000**锛坆ootloader 鍗?0x0鈥?x3FFF锛涙湰杞笉鍐?0x10000 浠ヤ笂鐨?OTA/鏃ュ織鍊欓€夊尯锛夈€?
褰撳墠涓昏仈璋冪増涓?**200 Hz 椋炴帶鑱旇皟**锛涘巻鍙?400 Hz 闀滃儚鍙綔鍥為€€鍙傝€冦€?

## 0. 瀵归綈淇鍊欓€夛紙寰呮棤妗ㄩ獙鏀讹紝涓嶆浛鎹㈡棩甯镐欢锛?

| 鐢ㄩ€?| 鍊欓€夋枃浠?| 瀛楄妭 | SHA256 | 鐑у綍鍦板潃 | 鏋勫缓寮€鍏?|
|---|---|---:|---|---|---|
| 姝ｅ父椋炴帶 | `archive/Robin_24G_Car_flight_control_alignfix.bin`（恢复：git show 412d6b5:firmware_delivery/candidates/Robin_24G_Car_flight_control_alignfix.bin） | 24900 | `008FB301A43782E1F74046C755FC8D942229C6468D68F18057C5E73AF8449087` | 0x4000 | `-DC_FLIGHT_CONTROL_EN=1` |
| 瑙ｉ攣璇婃柇 | `archive/Robin_24G_Car_flight_arm_debug_alignfix.bin`（恢复：git show 412d6b5:firmware_delivery/candidates/Robin_24G_Car_flight_arm_debug_alignfix.bin） | 30452 | `1FA9323EF35333E201C87A32E4AE6B00F87508C0CC725FFE93BDA10817A1E189` | 0x4000 | `-DC_FLIGHT_CONTROL_EN=1 -DC_FLIGHT_ARM_DEBUG=1` |

- 涓や唤鍊欓€夊潎浠庡悓涓€淇鎻愪氦鏋勫缓锛涙甯稿€欓€夋棤 UART 璇婃柇锛岃瘖鏂€欓€夊鐢ㄧ幇鏈?
  `--arm-debug` GUI/CSV銆?
- 搴旂敤鍖猴細`0x4000+24900=0xA144`銆乣0x4000+30452=0xB6F4`锛屽潎涓嶈秴杩?`0xF000`銆?
- **鏃ュ父 28500/`AA3D...` 浠跺拰 b3cb56f 鍥為€€浠朵繚鎸佸師鏍?*锛涘€欓€夋湭閫氳繃鏃犳〃楠屾敹鍓?
  涓嶆浛鎹㈡棩甯镐欢銆?
- 璇婃柇閲囬泦鍛戒护锛堟柊 CSV 鍚嶏級锛?

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
python uart_sensor_monitor.py --port COM12 --arm-debug --duration 60 --csv "..\data\arm_debug_alignfix.csv"
```

## 0.1 浠诲姟浜岋細鏃?OTA + 鏉胯浇鏃ュ織鍊欓€?

| 鐢ㄩ€?| 鍊欓€夋枃浠?| 瀛楄妭 | SHA256 | 鐑у綍鍦板潃 |
|---|---|---:|---|---|
| 鏃?OTA bootloader | [`candidates/Robin_24G_Bootloader_no_ota.bin`](../auxiliary/Robin_24G_Bootloader_no_ota.bin) | 6844 | `4BA1B269A24779D664360B1F405374975241E86E7D90291CB904EBB41D014096` | 0x0 |
| 200Hz 椋炴帶 + FlightLog | `candidates/Robin_24G_Car_flight_control_log.bin`（恢复：git show 59fddea^:firmware_delivery/candidates/Robin_24G_Car_flight_control_log.bin） | 27636 | `989AA5573CE4DE210278096E630AEBB11B88CA054F780D7B9F1BDA6071F33562` | 0x4000 |
| 鏃ュ織+鏃跺簭璇婃柇 | `candidates/Robin_24G_Car_flight_log_debug.bin`（恢复：git show 59fddea^:firmware_delivery/candidates/Robin_24G_Car_flight_log_debug.bin） | 33844 | `AE8C58EA4E2C154E4190B383930F916E1E8C9E0CEF5BC4AF17EFF556A1ED713A` | 0x4000 |
| 閬ユ帶鍣ㄥ綍鍒堕敭淇 | [`candidates/Robin_24G_Remote_logkey.bin`](../auxiliary/Robin_24G_Remote_logkey.bin) | 19880 | `C11CD83F5D19AFE5289DE60561A4D338B5290BB64974B407EA9C57596DE96F09` | 0x0 |

- 鏃ュ織鍖?`0x10000..0x1CFFF`锛?3脳4KiB锛夛紝甯冨眬 v2锛涘綍鍒剁敱閬ユ帶 K3鈥滄紨绀衡€濋敭 0x0004 鍚姩銆?
- v2 姣忔墖鍖?256B 澶淬€?5 涓?256B 鐗╃悊椤点€佹瘡椤?4 鏉?56B锛沚aseline/summary/tail 鍒嗘鍐欏叆锛屾棫 v1 浠嶅彲瀵煎嚭銆?
- 棣栫増 25Hz銆?50 鏉★紙绾?0s锛夛紝婊′簡鍋滄骞朵繚鐣欍€?
- 鍚姩/鎿﹂櫎锛氶仴鎺р€滄紨绀衡€濋敭 0x0004 涓婂崌娌匡紝鍥涜矾閿佸畾涓?PWM 鍏ㄩ浂鏃剁敱涓诲惊鐜墽琛岋紱涓嶅啀浣跨敤 BDT `LOG1`銆?
- BDT 璇诲洖 `0x10000` 璧?`0xD000` 瀛楄妭锛?

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
# 历史工具 flight_log_export.py 已从当前树移除：python flight_log_export.py --bin .\flight_log_dump.bin --out .\flight_log.csv
```

- 褰曞埗閿疄浣撲綅缃細閬ユ帶鏂瑰悜閿笂鎺掔涓変釜锛屼笣鍗?**鈥滄紨绀衡€?*锛屼綅浜庘€滃彸鈥濆拰鈥淜7鈥濅箣闂达紱
  浠ｇ爜鏄犲皠 `KEY_StuntShow -> RfSendKey_StuntShow(0x0004)`銆備氦浠樺墠浠嶉渶瀹炵墿鎶撳寘澶嶆牳銆?
- 搴旂敤绌洪棿锛歚0x4000 + 27636 = 0xABF4 <= 0xF000`锛屽墿浣?17420 瀛楄妭銆?
- **鏃?bootloader 涓庢棩蹇楀簲鐢ㄤ笉杩涘叆楠屾敹**锛涢』鍚岀儳鏃?OTA bootloader銆傛棫 bootloader
  鍥為€€浠舵槸 `firmware_baseline/Robin_24G_Bootloader_Flash/...`锛?2756 瀛楄妭锛?
  `46506F44720D2A56C04E6A3E69A54533DC5759F1B2847047359DD9ED13A96D52`锛夈€?
- 鏃跺簭璋冭瘯鍊欓€?`candidates/Robin_24G_Car_flight_log_debug.bin` 鐨?`ADT dm/sk/ld` 鍙祴鎺у埗鎷嶅嘲鍊笺€佽烦鎷嶅拰鏃ュ織涓㈡牱锛涘啓椤甸樆濉炰粛闇€涓婃澘瀹炴祴锛屽厛鎸夋棤妗ㄦ祴璇曠増楠屾敹銆?

## 1. 鏃ュ父鍙垪杩欎袱浠?

| 鐢ㄩ€?| 浜や粯鏂囦欢 | 瀛楄妭 | SHA256 | 鐑у綍鍦板潃 | 涓婁綅鏈?|
|---|---|---|---|---|---|
| **褰撳墠 200 Hz 椋炴帶锛堟棤瀹炴椂涓插彛锛?* | `archive/Robin_24G_Car_flight_control.bin`（恢复：git show 412d6b5:firmware_delivery/daily/Robin_24G_Car_flight_control.bin） | 28500 | `AA3D53590D2C366EE203B9840207ABCA4E434E5281C77A72FB9F4C59AFEEAB60` | 0x4000 | 姝ｅ父杩愯鏃犲疄鏃跺浘锛涘巻鍙叉姤鏂囦粛鍙敤 `--l400` 瑙ｆ瀽 |
| **鍏酱鏍″噯缁存姢鐗?* | [`daily/Robin_24G_Car_maint_269a.bin`](../auxiliary/Robin_24G_Car_maint_269a.bin) | 17716 | `F8E59BD29D35C2D8138F9CE60D5202C32907DFB50C7B469EFF60DF123B5C5C38` | 0x4000 | 涓変釜鏍″噯鑴氭湰锛涢粯璁?0x269A 鍏酱妯″紡 |

- **200 Hz 椋炴帶**锛氭瀯寤烘簮鐮?`f7cf2ae`锛岃涓哄熀绾垮崟鐙褰?
  `b3cb56f`锛涙瀯寤哄紑鍏?`-DC_FLIGHT_CONTROL_EN=1`銆?ms 鑺傛媿锛屾甯歌繍琛屼笉鍐嶅彂閫?
  `FCQ/FCS`銆丄/B銆佽鏃舵垨寤舵湡鎶ュ憡锛沗FlightTelemetry` 宸蹭粠涓婚暅鍍忛摼鎺ョЩ闄ゃ€?
  UART 搴曞眰淇濈暀缁欏悗缁仠鏈烘棩蹇楋紝鍘嗗彶鎶ユ枃瑙ｆ瀽鑳藉姏淇濈暀銆傚巻鍙?400 Hz 闀滃儚宸茬Щ鍒?
  `archive/`锛屼粎鍥為€€鐢ㄣ€?
- **搴旂敤绌洪棿**锛歚0x4000 + 28500 = 0xAF54 <= 0xF000`锛屽墿浣?**16556 瀛楄妭
  锛?x40AC锛?*锛涚浉姣旂Щ闄ゅ墠 42612 瀛楄妭锛岄暅鍍忕缉灏?**14112 瀛楄妭**銆?
- **鏈潵鏃ュ織鍊欓€?Flash**锛氬師 OTA 鏆傚瓨鍖?`0x10000鈥?x1BFFF`锛?8KB锛?2 涓?4KB
  鎵囧尯锛夊拰鏍囪鎵囧尯 `0x1C000鈥?x1CFFF`锛?KB锛夛紝鍚堣 13 涓墖鍖猴紱鏈疆涓嶆敼鍒嗗尯銆?
  涓嶅啓鏃ュ織锛岀暀寰呬换鍔′簩缁熶竴澶勭悊銆?
- **鍏酱鏍″噯缁存姢鐗?*锛氭瀯寤哄紑鍏?`-DC_MAINT_269A_EN=1`锛涘彧鍙?0x269A 鍘熷鍏酱浜岃繘鍒跺抚锛?
  绾?100Hz銆俙imu_axis_map.py`銆乣accel_six_face_cal.py`銆乣gyro_bias_cal.py` 涓変釜鑴氭湰閮界敤瀹冿紱
  榛樿锛堜笉鍔?`--attitude` / `--flight-control`锛夌殑鐩戣鍣ㄤ篃鑳界湅鍘熷鍏酱娉㈠舰銆?

> 缁存姢鐗堟槸鍘嗗彶鍘熶欢锛孲HA256 浠ョ幇瀛樻枃浠朵负鍑嗐€傜敤 e5f07f5/6395fba/褰撳墠婧愮爜鍋氬共鍑€閲嶅缓浼氬緱鍒?
> 鍚屾牱 17716 瀛楄妭浣嗗搱甯屼负 `E08B51FE...` 鐨勬枃浠讹紝璇存槑鍘嗗彶浠朵笉鏄敤褰撳墠 makefile 鐨勯摼鎺ラ『搴忕敓鎴愮殑锛?
> **涓嶈鐢ㄩ噸寤轰欢瑕嗙洊杩欎唤宸插湪鐢ㄧ殑鍘熶欢**锛岄櫎闈炲厛涓婃澘楠岃瘉銆?

## 2. 褰掓。鍙傝€冿紙淇濈暀鍙洖閫€鍘熶欢锛?

| 鐢ㄩ€?| 鏂囦欢 | 瀛楄妭 | SHA256 | 鐑у綍鍦板潃 | 璇存槑 |
|---|---|---|---|---|---|
| 鎷嗗垎鍓嶉鎺у洖閫€浠讹紙`b3cb56f`锛?| [`archive/Robin_24G_Car_flight_control_b3cb56f.bin`](../archive/Robin_24G_Car_flight_control_b3cb56f.bin) | 35108 | `F8607D150B56FCDABEDC10F1DE8AE514039CED1CCEB6F500DC5B35A3C8824BF5` | 0x4000 | 鎷嗗垎鍓?200Hz 鑱旇皟闀滃儚锛屼粎鍥為€€ |
| 鍘嗗彶 400 Hz 鑱旇皟鐗?| [`archive/Robin_24G_Car_rc_loop400.bin`](../archive/Robin_24G_Car_rc_loop400.bin) | 25156 | `3F8F62093D97F48E98F8F1B287C05011B4CDCA534CB74E49657F19AD547AA821` | 0x4000 | `7d01167`锛宍-DC_RC_LOOP_400_EN=1`锛孡400 闀胯锛屼粎鍥為€€ |
| 鍗曠嫭鐨?RC 鑱旇皟鐗?| [`archive/Robin_24G_Car_rc_bringup.bin`](../archive/Robin_24G_Car_rc_bringup.bin) | 18228 | `476628BD9A3FE679E857104A36956E611ECCE775E327FD8D3CC76235EE152F0F` | 0x4000 | 鏋勫缓寮€鍏?`-DC_RC_BRINGUP_EN=1`锛屼覆鍙ｈ緭鍑?`RC lk=...`锛涘綋鍓嶇洃瑙嗗櫒鏈В鏋愯繖绉嶆枃鏈紝浠呭綊妗?|
| 鍘嗗彶濮挎€佺増锛堥噸寤哄洖閫€浠讹級 | [`archive/Robin_24G_Car_att_bench_dad49ff_rebuilt.bin`](../archive/Robin_24G_Car_att_bench_dad49ff_rebuilt.bin) | 24852 | `54CE488F2F0AB045A924CFF2CFF25772798D0F02D12F841AD88276746D781BD1` | 0x4000 | 榛樿鍙版灦濮挎€佹ā寮忥紙`C_ATT_BENCH_EN=1`锛屾棤鑱旇皟瀹忥級锛屼覆鍙ｈ緭鍑?`ATT ...` / `STA ...`锛涚洃瑙嗗櫒鐢?`--attitude` |

鍘嗗彶濮挎€佺増鐨勮鏄庤鍗曠嫭鐪嬶細

- 鍘熸潵鐨?`Robin_24G_Car_Flash.bin`锛?4852 瀛楄妭锛屾彁浜?`766ae75` 璁板綍 SHA256 鍓嶇紑 `DFFB6463...`锛?
  鍦?`40cae79` 鐨?L400 鏋勫缓涓鍚屽悕閫氱敤鏂囦欢瑕嗙洊锛屼粨搴撳拰鏋勫缓鐩綍閲岄兘宸茬粡鎵句笉鍒板師浠躲€?
- 鏈洰褰曠殑褰掓。浠舵槸鐢?`dad49ff` 婧愮爜閲嶆柊鏋勫缓鐨勫Э鎬佸洖閫€浠讹紝澶у皬鍚屼负 24852 瀛楄妭銆佹ā寮忎负
  `ATT/STA` 鏂囨湰锛屼絾**娌℃湁鍜屼涪澶辩殑鍘熶欢閫愬瓧鑺傛瘮瀵硅繃**锛屽搱甯屾槸鏂版枃浠剁殑 `54CE488F...`銆?
  瀹冭兘浣滀负 `--attitude` 鐨勫洖閫€闀滃儚锛屼絾涓嶈兘鍐掑厖鍘熶欢銆?
- 濡傛灉浠ュ悗浠庢棫鐢佃剳/鏃х儳褰曠洰褰曟壘鍥炲師浠讹紝搴斿厛姣斿 `DFFB6463...` 鍓嶇紑鍜?24852 瀛楄妭锛屽啀鏇挎崲鏈綊妗ｄ欢銆?

### 涓撶敤瑙ｉ攣璇婃柇闀滃儚

`archive/Robin_24G_Car_flight_arm_debug.bin`（恢复：git show f7cf2ae:firmware_delivery/arm_debug/Robin_24G_Car_flight_arm_debug.bin）

```text
33876 瀛楄妭
SHA256 DFDBE4E4C6888388EAC037DF88333A55E796A7C054A80C2C045A2705458A3955
鐑у綍鍦板潃 0x4000
0x4000 + 33876 = 0xC454 <= 0xF000锛屽墿浣?11180 瀛楄妭
```

鏋勫缓寮€鍏?`-DC_FLIGHT_ARM_DEBUG=1`锛涙寮忛暅鍍忎粛闈欓粯锛屼氦浠樹欢鍝堝笇涓嶅彉銆?
璇婃柇闀滃儚璧板悓涓€ IMU/閬ユ帶/瑙ｉ攣/PWM 璺緞锛屼粎棰濆浠庝富寰幆闈為樆濉炲彂閫侊細

- `ADB` 鍚姩锛宍st` 鏄?IMU 鍒濆鍖栫湡瀹炶繑鍥炵爜锛宍rb` 鏄?lpf 鍥炶锛?
- `ADS` 姣忕鎽樿锛?
- `ADI` 姣忕鍏酱璇诲彇鎴愬姛/澶辫触銆佹渶闀胯繛缁潤缃€侀潤缃墦鏂師鍥犺鏁帮紱
- `ADU` 姣忔鏂?`0002` 鐨勫師濮嬫补闂?鍥涜酱/闂ㄩ檺/鎺ュ彈鎴栨嫆缁濓紱
- `ADG` 琚嫆缁濇椂鐨勪笁杞村姞閫熷害锛坢g锛夊拰瑙掗€熷害锛圦10锛夛紱
- `ADO` 瑙ｉ攣鍚庣涓€鎷嶏紱
- `ADL` 瑙ｉ攣鍚庨攣鍥烇紱
- `ADE` 鎬ュ仠鍚庣殑鍥涜矾闆?PWM銆?

GUI 鍛戒护锛?

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code\tools"
python uart_sensor_monitor.py --port COM12 --arm-debug --duration 60 --csv "..\data\arm_debug.csv"
```

榛樿鍥惧舰绐楀彛锛屽洓鍧椾緷娆′负 IMU/濮挎€併€侀仴鎺?鎸夐敭銆佽В閿佺粨鏋溿€佸洓璺?PWM锛?
`--no-plot` 鏄帶鍒跺彴澶囩敤銆傜獥鍙ｅ叧闂細閲婃斁涓插彛骞跺啓瀹?CSV銆?
CSV 鍚澘绔椂闂淬€佷富鏈烘帴鏀舵椂闂淬€佸皾璇曠紪鍙枫€佽瘖鏂瓧娈靛拰鍘熷琛屻€?

## 3. 鏋勫缓浜х墿 鈮?浜や粯闀滃儚

鏋勫缓鐩綍锛?

```text
telink_b85m_platform_src1015\project\tlsr_tc32\tc122x\Robin_24G_Car_Flash\
```

杩欓噷鐨勯€氱敤 `.bin` 涓庢寜妯″紡鍛藉悕鐨勬瀯寤哄壇鏈?*宸叉竻鐞?*锛屼笉鍐嶄綔涓轰氦浠樿矾寰勪繚鐣欙細
`Robin_24G_Car_Flash.bin`銆乣Robin_24G_Car_rc_loop400.bin`銆乣Robin_24G_Car_maint_269a.bin`銆?
`Robin_24G_Car_rc_bringup.bin`銆乣Robin_24G_Remote_Flash.bin`銆?
`Robin_24G_Bootloader_Flash.bin` 鍏?6 浠斤紝鍒犻櫎鍓嶉兘宸蹭笌涓嬫柟淇濈暀浠堕€愪釜鏍稿鍝堝笇銆?

鏋勫缓鐩綍褰撳墠涓讳骇鐗╋細

```text
Robin_24G_Car_flight_control.bin   28500 瀛楄妭
SHA256 AA3D53590D2C366EE203B9840207ABCA4E434E5281C77A72FB9F4C59AFEEAB60
.text 27976 / .data 440 / .bss 1246 / 閾炬帴鍣ㄦ爤棰勭暀 600 瀛楄妭
```

鏋勫缓 post-build 宸叉帴鍏?`tools/check_bin_size.py --limit 45056`锛氳秴闄愯繑鍥為潪闆跺苟
鍋滄鍙戝竷锛涗氦浠樺壇鏈敱 `tools/package_flight_control.py` 妫€鏌ュ悗鍐嶅師瀛愬鍒躲€?
娓呭崟涓?`build_commit` 璁板綍**瀹為檯鏋勫缓婧愮爜**锛宍behavior_baseline` 鍗曠嫭璁板綍
`b3cb56f`锛屼袱鑰呬笉鍐嶆贩鐢ㄣ€?

鎷嗗垎鍚?`UserRxdFunc.c` 鍙繚鐣欐澘绾у叆鍙ｅ拰鏃犵嚎瑙ｇ爜锛?ms 璋冨害鍦?`FlightLoop`锛?
`RcInput`銆乣AttitudeControl`銆乣RateControl`銆乣MotorMixer`銆乣FlightSafety`
鍚勮嚜鎸佹湁鐘舵€併€備富椋炴帶涓嶅啀閾炬帴 `FlightTelemetry`锛屾甯歌繍琛屾椂鏃?FCQ/FCS銆?
A/B銆佸垎椤硅鏃舵垨寤舵湡鎶ュ憡锛沗UserUart` 搴曞眰淇濈暀銆備笂鐢甸粯璁ら攣瀹氾紱宸︿晶涓婇敭闀挎寜
鍙?`0002`锛屽湪娌归棬浣庝綅銆佷笁杞村洖涓€佸Э鎬佸氨缁€侀摼璺湁鏁堜笖璇ュ寘鏈夋晥鏃惰В閿侊紱
宸︿晶涓嬮敭鐭寜鍙?`0001`锛屾敹鍒板嵆鎬ュ仠骞舵竻鍥涜矾銆傛瘡涓簨浠舵部鍙鐞嗕竴娆★紱
鎬ュ仠/澶辫仈/濮挎€佸紓甯稿悗蹇呴』鏂扮殑 `0002`銆?

鎷嗗垎鍓?`_ctrl` 宸茬Щ鍏?`archive/Robin_24G_Car_flight_control_b3cb56f.bin`
锛?5108 / `F8607D15...`锛夛紱`_sched.bin` 浠嶇暀鍦ㄦ瀯寤虹洰褰曚綔璋冨害鍥為€€鍙傝€冿紝
涓よ€呴兘涓嶅啀浣滀负褰撳墠涓昏仈璋冮暅鍍忋€侫/B 鍙版灦璇婃柇宸蹭笉闅忎富闀滃儚鎻愪緵銆?

**OTA 鍐冲畾锛堟湰杞級**锛氳皟璇曟湡闂村仠鐢?OTA锛涘師 OTA 鏆傚瓨鍖哄彧浣滀负椋炶鏃ュ織鍊欓€夛紝
涓嶅湪鏈疆鏀?Flash 鍒嗗尯銆丱TA 鍚姩璺緞鎴栨棩蹇楀啓鍏ャ€傝繖浜涗笌鏃ュ織钀界洏涓€璧锋斁鍒颁换鍔′簩銆?

浠ュ悗閲嶆柊缂栬瘧浠嶄細鐢熸垚 `Robin_24G_Car_Flash.bin`銆乣.lst`銆乣.elf` 绛夐€氱敤浜х墿锛?
**涓嶈**鎸夋枃浠跺悕鍒ゆ柇瀹冩槸濮挎€佺増銆佺淮鎶ょ増杩樻槸 L400 鐗堬紱鐑у綍浼樺厛浣跨敤
`firmware_delivery/daily/` 涓嬬殑浜や粯鍓湰锛屽苟鎸変笂琛ㄧ殑 SHA256 鏍稿銆?

## 4. 鏋勫缓妯″紡鏍稿鏂规硶

鏈疆涓嶆槸鍙湅鏂囦欢鍚嶏紝鍋氫簡涓夊眰鏍稿锛?

1. **鍝堝笇**锛氬鍙楃増鏈鐞嗙殑鏃ュ父/褰掓。浠躲€佸熀绾垮拰鏋勫缓鐩綍鐨勫綋鍓?鍘嗗彶闀滃儚
   鍒嗗埆璁＄畻 SHA256銆?
2. **闀滃儚鍐呭瓧绗︿覆**锛?
   - 200 Hz 椋炴帶锛氫笉寰楀寘鍚?`FCQ`/`FCS`銆乣L400Q`/`L400S`銆乣L400D` 鍙戦€佸瓧绗︿覆锛?
   - RC 鑱旇皟锛氬寘鍚?`RC lk=`锛?
   - 濮挎€侊細鍖呭惈 `ATT t=`銆乣STA n=`锛?
   - 缁存姢锛氫互涓婃枃鏈兘娌℃湁锛屽彧鏈?0x269A 浜岃繘鍒跺抚閫昏緫銆?
3. **閲嶅缓瀵圭収**锛?
   - 褰撳墠椋炴帶鍦?`-DC_FLIGHT_CONTROL_EN=1` 涓嬪共鍑€閲嶅缓涓ゆ锛屽搱甯岄兘鏄?`AA3D5359...`锛?
   - 鏃?`C_RC_LOOP_400_EN` 浠呬綔涓哄吋瀹瑰埆鍚嶏紝涓嶅啀浣滀负鏂版瀯寤哄叆鍙ｏ紱
   - 缁存姢/RC/濮挎€佺殑鍘嗗彶鍘熶欢涓庘€滃悓婧愮爜 + 褰撳墠 makefile 閾炬帴椤哄簭鈥濈殑閲嶅缓浠跺ぇ灏忕浉鍚屻€佸搱甯屼笉鍚岋紝
     璇存槑鍘嗗彶浠朵娇鐢ㄤ簡涓嶅悓鐨勯摼鎺ラ『搴?鏋勫缓鐜銆傚巻鍙蹭欢淇濈暀鍘熸牱锛屼笉鐢ㄩ噸寤轰欢鏇挎崲銆?

## 5. 蹇€熸牳瀵?

```powershell
Set-Location "E:\娉℃搏绾搁鏈篭code"
Get-FileHash "firmware_delivery\archive\Robin_24G_Car_flight_control.bin" -Algorithm SHA256
Get-FileHash "firmware_delivery\daily\Robin_24G_Car_maint_269a.bin" -Algorithm SHA256
```

鏈熸湜鍊煎氨鏄 1 鑺傝〃鏍奸噷鐨勪袱涓?SHA256銆?

涔熷彲浠ョ洿鎺ヨ窇娓呭崟鏍稿锛?

```powershell
python firmware_delivery\verify_hashes.py
```

**閫€鍑虹爜鍙ｅ緞**锛氬彧鐢卞彈鐗堟湰绠＄悊鐨勬棩甯搁暅鍍忋€佸綊妗ｉ暅鍍忓拰鍘熷鍩虹嚎鍐冲畾銆傛瀯寤虹洰褰曢噷鐨?
閫氱敤 `Robin_24G_Car_Flash.bin` 宸叉竻鐞嗭紝閲嶆柊缂栬瘧鎵嶅彲鑳藉嚭鐜帮紝骞插噣妫€鍑烘椂涔熶笉瀛樺湪锛?
鑴氭湰鍙墦鍗?`[鍙傝€?缂哄け]` / `[鍙傝€?鍙樺寲]` / `[OK]`锛?*涓嶅奖鍝嶉€€鍑虹爜**锛?
浜や粯闀滃儚浠嶈兘閫氳繃鏍稿銆?

杩欎袱涓満鏅紙鏋勫缓浜х墿缂哄け/鍝堝笇鍙樺寲浠嶉€氳繃锛屾棩甯搁暅鍍忓彉鍖栨墠澶辫触锛夌殑鑷祴锛?

```powershell
python firmware_delivery\test_verify_hashes.py
```

## 6. 鍜岀洃瑙嗗櫒/鏍″噯鑴氭湰鐨勫搴斿叧绯?

| 闀滃儚 | 鐩戣鍣ㄥ弬鏁?| 鏍″噯鑴氭湰 |
|---|---|---|
| 200 Hz 椋炴帶锛堟棤瀹炴椂涓插彛锛?| 鏃狅紱鍘嗗彶鎶ユ枃鍙敤 `--l400` 瑙ｆ瀽 | 涓嶉€傜敤锛堟甯歌繍琛屼笉鍙戝疄鏃舵枃鏈級 |
| 鍏酱鏍″噯缁存姢鐗?| 榛樿浜岃繘鍒跺抚妯″紡锛堜笉鍔?`--attitude` / `--flight-control`锛?| `imu_axis_map.py`銆乣accel_six_face_cal.py`銆乣gyro_bias_cal.py` |
| 鍘嗗彶濮挎€佺増锛堝綊妗ｏ級 | `--attitude` | 涓嶉€傜敤 |
| RC 鑱旇皟鐗堬紙褰掓。锛?| 褰撳墠鏈В鏋愶紙鏂囨湰 `RC lk=...`锛?| 涓嶉€傜敤 |

鍏蜂綋涓插彛鍛戒护瑙?[`../tools/README.md`](../../tools/README.md) 绗?4 鑺傘€?
