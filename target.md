현재 폴더는 로봇 시뮬레이션 및 제작을 위한 폴더이다.
먼저 로봇의 구조를 결정하고, 해당 구조에 맞는 칩, 센서와 서보 모터의 스펙을 정의하고 신체 구조에 대한 디자인도 짆행 할것임. 
기본적인 HW 정의가 끝나면 해당 내용을 기반으로 일어서기, 걷기 시뮬레이션을 진행할 예정이다. 


먼지 최초의 로봇 구조는 다음과 같다(초판)

name: Nano CLOiD 연필깎이형 C안   # 이족형, 17축. 기구 개념안 — 보행·간섭 미검증
frame: x=전방, y=좌, z=상
base: torso (달걀형 몸통, 부유 베이스)

head:  # 3축, 몸통 상단 중앙 기둥 위에 돔형 헤드(전면 단안 카메라)
  - {name: head_lift,  type: prismatic, axis: z}   # 상하 승강
  - {name: head_yaw,   type: revolute,  axis: z}   # 좌우 회전
  - {name: head_pitch, type: revolute,  axis: y}   # 상하 기울임

arm (좌우 대칭, 3축 × 2):  # 몸통 측면 어깨, 손은 둥근 끝(그리퍼 없음)
  - {name: shoulder_pitch, axis: y}
  - {name: shoulder_roll,  axis: x}
  - {name: elbow_pitch,    axis: y}

leg (좌우 대칭, 4축 × 2):  # 고관절 구동부는 몸통 하부 내부에 수납
  - {name: hip_roll,    axis: x}
  - {name: hip_pitch,   axis: y}
  - {name: knee_pitch,  axis: y}
  - {name: ankle_pitch, axis: y}
  foot: 넓적한 평판형 발바닥

posture: CLOiD 다리 형상 — 무릎을 굽힌 기본 자세(측면도 기준 대퇴 전방, 정강이 후방 기울임)
missing_dof: 고관절 요 없음, 발목 롤 없음   # 선회·좌우 균형이 제한됨
tbd: 전체 키, 링크 길이(대퇴/정강이/상완/전완), 발 크기, 좌우 고관절 간격,
     총 질량과 링크별 배분, 액추에이터(토크·속도·가동 범위), 헤드 승강 스트로크