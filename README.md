# ExcaSimulator

Meta Quest 3에서 플레이하는 굴착기 VR 시뮬레이터입니다. 렌더링은 노트북(RTX 5070)이 하고, Quest 3는 Quest Link로 화면과 컨트롤러 입력만 담당합니다. 엔진은 Unreal Engine 5.8입니다.

## 개발 계획

1. **기술 검증 프로토타입** (현재 단계): 굴착기 관절·스틱 조작, 흙 파기, 벽 파괴, VR 성능 확인. 물리 계산과 화면 표시를 인터페이스로 분리
1.5. **비주얼·성능 기준**: 리깅된 굴착기·운전석 에셋 적용, 베이크 조명, Quest 3 72 Hz 측정
2. **기술 검증 두 갈래** (병행)
   - 2a. UE 지형: 흙 모양은 UE가 원본으로 관리 (격자 세분화, GPU 표시, 충돌 부분 갱신, 흙 파티클)
   - 2b. Chrono 연동: Chrono를 UE에 라이브러리로 넣고, 굴착 저항력은 Chrono가 계산
3. **튜토리얼 모드**: 관절별 조작, 조합 동작, 주행, 안전 규칙을 단계별로 훈련
4. **시나리오 2개 (1인용)**: 트렌칭, 데몰리션
5. **2인 LAN 대전**: 노트북 2대, 플레이어별 작업 구역 분리 (자세와 점수만 전송), 작업 시간 + 안전 감점으로 승부
6. **데모 다듬기**: 사운드, 진동, 최적화

물리와 Chrono 연동 구조는 [Docs/PhysicsInterface.md](Docs/PhysicsInterface.md)에 정리했습니다.

## 1단계 프로토타입에 들어있는 것

에디터에서 만들어야 하는 에셋 없이, 전부 C++ 코드와 엔진 기본 도형으로 만들었습니다. 실제 모델은 1.5단계에서 바꿉니다.

| 클래스 | 하는 일 |
|---|---|
| `AExcavatorPawn` | 입력, 운전석 VR 카메라, 관절 각도대로 모델 배치, 주행, 흙 담기·쏟기 |
| `IExcavatorPhysics` | 물리 백엔드 인터페이스. 명령과 버킷 접촉 정보를 받아 관절·주행·굴착 저항력을 돌려줌 |
| `FKinematicExcavatorPhysics` | 현재 백엔드. 관절이 명령 속도로 부드럽게 가속하고 한계각에서 멈춤 (240 Hz 고정 스텝) |
| `ADigTerrain` | 32 m × 32 m 변형 가능 지형 (20 cm 격자). 버킷으로 파면 깎이고, 쏟은 흙은 안식각 34°로 쌓임 |
| `ASoilClump` | 버킷에서 쏟아지는 흙덩이 (물리). 바닥에 멈추면 지형으로 합쳐짐 |
| `ABrickWall` | 물리 벽돌 203개로 쌓은 6 m × 2.8 m 벽 (데몰리션 테스트용) |
| `AExcaGameMode` | 굴착기를 플레이어로 지정하고, 지형과 벽이 레벨에 없으면 생성 |

## 노트북에서 처음 실행하기

### 준비물

- Unreal Engine 5.8.4 (Epic Games Launcher)
- Visual Studio 2022, 설치 항목: "C++를 사용한 게임 개발" 워크로드
- Meta Quest Link 앱 (PC용), USB-C 케이블 (Air Link도 가능하지만 처음엔 케이블 권장)

### 순서

1. 저장소를 받습니다: `git clone https://github.com/hsahn72/ExcaSimulator.git`
2. `ExcaSimulator.uproject`를 우클릭해서 **Generate Visual Studio project files**를 누릅니다.
3. `ExcaSimulator.uproject`를 더블클릭합니다. "모듈을 다시 빌드할까요?"가 나오면 **예**를 누릅니다. 몇 분 걸립니다.
   - 빌드가 실패하면 `ExcaSimulator.sln`을 Visual Studio로 열고 `Development Editor` / `Win64`로 빌드한 뒤, 오류 메시지를 알려주세요.
4. 에디터에서 **File > New Level > Basic**으로 새 레벨을 만듭니다.
   - 아웃라이너에서 **Floor**를 삭제합니다. 지형이 그 자리에 생성됩니다.
   - **PlayerStart**가 없으면 Place Actors 패널에서 하나 추가하고 위치를 (0, 0, 100)으로 둡니다.
   - `Content/Maps/Proto`로 저장합니다.
5. **Edit > Project Settings > Maps & Modes**에서 Editor Startup Map과 Game Default Map을 `Proto`로 지정합니다.
6. 키보드로 먼저 확인: 툴바의 Play(▶)를 눌러 아래 키보드 조작이 되는지 봅니다.

### Quest 3로 실행하기

1. Quest Link 앱의 **설정 > 일반**에서 **OpenXR 런타임**을 Meta Quest Link로 지정합니다.
2. Quest 3를 케이블로 연결하고, 헤드셋에서 **Quest Link**를 켭니다.
3. 에디터 툴바 Play 옆 ▼ 메뉴에서 **VR Preview**를 누릅니다.
4. 의자에 앉아 정면을 보고 오른손 **A 버튼**을 눌러 운전석 위치를 맞춥니다. (시작 1초 후 한 번 자동으로 맞춥니다.)

## 운전석 모델 불러오기

운전석 내부(프레임, 시트, 콘솔, 조이스틱, 주행 레버, 모니터)는 `Tools/Blender/build_cab.py`가 코드로 만든 모델입니다. FBX 파일은 `Art/Cab/`에 들어 있습니다. 불러오지 않으면 예전 상자 운전석이 대신 나옵니다.

1. 에디터에서 **Tools > Execute Python Script...**를 누르고 `Tools/UE/import_cab.py`를 고릅니다. 메시 6개가 `/Game/Excavator/Cab`에 만들어집니다.
   - 메뉴가 없으면 **Edit > Plugins**에서 "Python Editor Script Plugin"을 켜고 에디터를 다시 시작합니다.
   - 스크립트 대신 `Art/Cab` 폴더의 FBX 6개를 Content Browser의 `Excavator/Cab` 폴더로 끌어다 놓아도 됩니다. 이름은 그대로 둡니다.
2. Play를 다시 누르면 새 운전석이 보이고, 스틱을 움직이면 조이스틱과 주행 레버가 같이 기울어집니다.
3. 확인할 것: 시트가 앞유리 쪽을 보고 있는지, 모니터가 오른쪽 앞 기둥에 있는지. 반대로 보이면 알려주세요 (FBX 축 변환 문제).

창유리는 기본으로 숨겨 두었습니다. Pawn의 Details 패널 `Excavator|Cab`에서 `bShowCabGlass`를 켜면 보입니다.

치수나 모양을 바꾸려면 `build_cab.py`를 고치고 다시 실행한 뒤 1번을 반복합니다. Blender 4.2 이상이 필요합니다.

```
blender --background --python Tools/Blender/build_cab.py -- --repo . --preview
```

생김새는 현행 20톤급 Cat 320 운전석 사진(검은 프레임, 밝은 회색 내장재, 세로형 모니터, T자 주행 레버)을 참고했습니다. 로고는 넣지 않았습니다.

| 운전석 시점 | 앞에서 본 시트 | 조작부 | 바깥 |
|---|---|---|---|
| ![](Docs/images/cab_operator_view.png) | ![](Docs/images/cab_rear_view.png) | ![](Docs/images/cab_controls.png) | ![](Docs/images/cab_outside.png) |

## 굴착기 본체 모델 불러오기

하부체(트랙, 스프로킷, 아이들러, 롤러, 선회 베어링), 상부체(선회 프레임, 엔진 후드, 카운터웨이트, 연료/공구함, 붐 풋), 붐, 암, 버켓, 유압 실린더 4개는 `Tools/Blender/build_machine.py`가 만듭니다. FBX 파일은 `Art/Machine/`에 있고, 관절 위치와 실린더 핀은 `Source/ExcaSimulator/MachineLayout.h`에 같이 써집니다.

1. 운전석과 같은 `Tools/UE/import_cab.py`를 실행하면 메시 15개가 `/Game/Excavator/Machine`에 함께 만들어집니다.
2. Play를 누르면 상자 본체 대신 새 본체가 보입니다. 실린더는 매 프레임 두 핀 사이로 다시 맞춰지므로, 붐/암/버켓을 움직이면 로드가 늘었다 줄었다 합니다.
3. 상자 본체는 보이지 않는 충돌체로 그대로 남습니다.
4. 버켓은 암 끝 핀에 걸려 있고, 버켓 실린더는 가이드 링크(암 쪽)와 푸시 링크(버켓 쪽)가 만나는 점을 밀어 버켓을 돌립니다. 링크 위치는 매 프레임 4절 링크로 계산됩니다.

주요 치수는 Doosan DX225LC 운전자 매뉴얼의 General Dimensions 표(5.7 m 붐, 2.9 m 암)를 따릅니다: 트랙 게이지 2390, 슈 600, 텀블러 거리 3650, 트랙 길이 4445, 후방 선회 반경 2750, 상부체 폭 좌 1400 / 우 1310 mm. 붐은 선회 중심선 위에 있습니다. 붐 풋, 실린더 핀, 링크 길이, 붐 모양, 상부체 높이는 매뉴얼 57쪽 측면도를 붐·암 길이로 축척(1 px = 5.75 mm)을 맞춰 잰 값이라 수 cm 오차가 있을 수 있습니다. 붐/암 관절 한계는 58쪽 작업 범위(지면 최대 굴삭 반경 9730, 최대 굴삭 깊이 6620, 최대 굴삭 높이 9750, 버켓 핀 최대 높이 8455 mm)에 맞췄습니다.

```
blender --background --python Tools/Blender/build_machine.py -- --repo .
```

## 조작법 (ISO 방식)

| 입력 | Quest 컨트롤러 | 키보드 |
|---|---|---|
| 선회 좌/우 | 왼쪽 스틱 좌/우 | A / D |
| 암 펴기/당기기 | 왼쪽 스틱 앞/뒤 | W / S |
| 붐 내리기/올리기 | 오른쪽 스틱 앞/뒤 | ↑ / ↓ |
| 버킷 오므리기/펴기 | 오른쪽 스틱 좌/우 | ← / → |
| 주행 모드 (누르고 있는 동안) | 왼쪽 그립 | Shift |
| 주행 모드에서 좌/우 궤도 | 왼쪽 스틱 앞뒤 / 오른쪽 스틱 앞뒤 | W·S / ↑·↓ |
| 운전석 위치 다시 맞추기 | A 버튼 | R |
| 처음부터 다시 | B 버튼 | Backspace |

게임패드(Xbox 패드)도 같은 배치로 동작합니다.

## 1단계에서 확인할 것

- [ ] 빌드와 VR Preview 실행이 되는가
- [ ] **프레임**: 콘솔(`~`)에 `stat unit`을 입력하면 노트북 화면의 미러 창에 표시됩니다. Quest 3 72 Hz 기준 Frame 13.9 ms 이하, 90 Hz 기준 11.1 ms 이하가 목표
- [ ] 스틱 조작 방향이 실제 굴착기 감각과 맞는가, 속도는 적당한가
- [ ] 흙을 파서 버킷에 담고, 버킷을 펴면 흙이 쏟아져 쌓이는가
- [ ] 벽돌 벽을 버킷이나 붐으로 밀면 무너지는가, 이때 프레임이 떨어지는가
- [ ] 선회할 때 VR 멀미가 심한가

속도, 관절 각도 한계, 버킷 용량 같은 값은 굴착기 Pawn의 Details 패널 `Excavator` 카테고리에서 바꿀 수 있습니다.

## 알려진 한계 (다음 단계에서 개선)

- 굴착기는 물리 시뮬레이션이 아닌 키네마틱 방식이라, 땅이나 벽에 막히지 않고 통과합니다. 버킷이 가득 차면 더 파지지 않고 땅을 통과합니다.
- 굴착기는 지형의 기울기를 따라 기울지 않고 높이만 따라갑니다.
- 운전석 밖(붐, 암, 버킷, 상부체, 하부체)은 아직 상자로 만든 임시 모델입니다.
- 손 컨트롤러 모델과 운전석 레버는 아직 표시되지 않습니다.
