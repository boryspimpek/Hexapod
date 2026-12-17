# Konfiguracja robota czworonożnego.

# --- Geometria nóg i mocowań ---

# Długości segmentów nogi [mm].
l_coxa, l_femur, l_tibia = 40.0, 80.0, 121.25

# l_tibia kończy się na wydruku; gumowa stopa sięga jeszcze tyle niżej [mm]. Punkt stopy
# w całym programie (IK, z_height, pozycje) to spód gumy, czyli podłoga.
# Średnia z modelu w Fusion 360: zależnie od pochylenia tibii od 8 (20°) do 11.4 (40°).
FOOT_HEIGHT = 9.5

# Współrzędne (x, y, z) [mm] w lokalnym układzie danej nogi.
z_height = -60
x_offset_front = 100
y_offset_front = 100
x_offset_rear = - x_offset_front
y_offset_rear = y_offset_front
p_start = {
    'lf': (x_offset_front, y_offset_front, z_height),
    'rf': (x_offset_front, y_offset_front, z_height),
    'lr': (x_offset_rear, y_offset_rear, z_height),
    'rr': (x_offset_rear, y_offset_rear, z_height),
}




################################################### --- Parametry kroku i rodzaje chodu --- ####################################################

trot_gait_speed = 1.0  # liczba cykli chodu na sekundę
crawl_gait_speed = 0.25  # liczba cykli chodu na sekundę

step_length = 120.0  # maksymalna długość kroku [mm]
MIN_STEP_LENGTH = 20.0  # minimalna długość kroku przy aktywnym ruchu [mm]

step_height = 60.0  # wysokość unoszenia stopy [mm]

turn_step_angle = 30.0  # obrót na cykl chodu przy pełnym wychyleniu drążka [°]
MIN_TURN_STEP_ANGLE = 10.0  # minimalny obrót na cykl chodu przy aktywnym ruchu [°]

BODY_SHIFT_MAX = 60.0  # przesunięcie na oś przy pełnym wychyleniu prawego drążka [mm]
BODY_TILT_MAX = 20.0  # przechył na oś przy pełnym wychyleniu lewego drążka z R1 [°]
BODY_POSE_SMOOTHING_SECONDS = 0.30  # stała czasowa wygładzania body_shift/body_tilt [s]

HEIGHT_STEP = 5.0  # zmiana wysokości na naciśnięcie D-pada [mm]
HEIGHT_LIMITS = (-110.0, 40.0)  # zakres z_height podczas sterowania [mm]

ramp_time = 0.25  # czas narastania/zanikania prędkości chodu [s]
# Maks. szybkość zmiany kroku (długości i kierunku) / kąta skrętu podczas chodu. Każda
# taka zmiana przesuwa też stopy stojące na ziemi, więc szybka zmiana = poślizg.
STRIDE_RATE = 200.0  # [mm/s]
TURN_STRIDE_RATE = 60.0  # [°/s]

REST_HEIGHT = 0.0  # wysokość spoczynkowa [mm]

POSE_TRANSITION_SECONDS = 1.0  # czas płynnego przejścia po REST/WALK [s]

# Postawy przełączane w symulatorze (D-pad w lewo / w prawo), od najniższej. Zapisane
# przyciskiem "Save to ..." są w stances.json i mają pierwszeństwo.
STANCES = {
    "low": {"x_offset_front": 115, "y_offset_front": 115, "z_height": -50},
    "normal": {"x_offset_front": x_offset_front, "y_offset_front": y_offset_front,
               "z_height": z_height},
    "high": {"x_offset_front": 80, "y_offset_front": 80, "z_height": -100},
}
STANCE_CHANGE_SECONDS = 4.0  # zmiana postawy noga po nodze [s]
STANCE_CHANGE_LIFT = 30.0  # uniesienie stopy przy tej zmianie [mm]
STANCE_CHANGE_MARGIN = 15.0  # tyle CoM jest w głąb trójkąta trzech nóg [mm]; więcej (do 25), gdy robot się chwieje
STANCE_CHANGE_SERVO_SPEED = 200.0  # gdy serwo musiałoby być szybsze [°/s], zmiana trwa dłużej

# Symulator: stabilność statyczna (CoM = środek geometryczny korpusu).
CONTACT_TOLERANCE = 2.0  # stopa uznana za podparcie, gdy jest najwyżej tyle nad podłożem [mm]
STABILITY_WARNING_MARGIN = 10.0  # margines CoM od krawędzi poniżej którego ostrzegamy [mm]




########################### --- Przesunięcia wynikające z montażu i mechaniki, dodawane do kątów z kinematyki --- ####################################################

COXA_ZERO = 90.0  # przesunięcie coxa, aby 0° było wzdłuż osi robota
# W offsetach jest też to, jak orczyk siedzi na wieloklinie przy 90° (ząb co 14.4°), dlatego
# z samego modelu 3D nie da się ich odczytać. Model: zgięcie femura 8.1°, tibii 19.7°.
TIBIA_OFFSET = -20.0  # korekta uwzględniająca wygięcie segmentu tibia
FEMUR_OFFSET = 15.0  # korekta uwzględniająca wygięcie segmentu femur




#################################################### --- Serwa i kalibracja --- ####################################################################

# Indeksy pól w krotce (servo_id, inverted, limits, trim).
# Trimy femurów dobrane 2026-12-17 tak, żeby prześwit robota zgadzał się z z_height.
# Trimy dobiera się w "zero" i "home". Nogi wyprostowane na leżąco (strech, lie1-lie4) mają
# osobną wysokość każdej stopy w poses.json, bo jeden trim nie pasuje do obu końców zakresu tibii.
# femury: limity zwężone do wspólnego zakresu logicznego 43.5-179.5 (oryg. 40-180 / 0-140),
# zależą od trimów, po zmianie trimu przelicz.
SERVO_ID, INVERTED, LIMITS, TRIM = 0, 1, 2, 3

LEGS = {
    'lf': {
        'coxa':  (1,  True,  (35, 160),  0.0),
        'femur': (2,  False, (40, 176), -3.5),
        'tibia': (3,  False, (0, 150),   0.0),
    },
    'rf': {
        'coxa':  (4,  False, (20, 145),  0.0),
        'femur': (5,  True,  (0, 136),   -0.5),
        'tibia': (6,  True,  (30, 180),  0.0),
    },
    'lr': {
        'coxa':  (7,  True,  (20, 145),  0.0),
        'femur': (8,  True,  (1.5, 137.5), 1.0),
        'tibia': (9,  True,  (30, 180),  0.0),
    },
    'rr': {
        'coxa':  (10, False, (35, 160),  0.0),
        'femur': (11, False, (41.5, 177.5), -2.0),
        'tibia': (12, False, (0, 150),   0.0),
    },
}

# Zmierzone (oryginalne) limity wszystkich serw, w przestrzeni serwa, Limity w LEGS mogą być z nich pochodną (np. femury zwężone pod trimy).
MEASURED_LIMITS = {
    1:  (35, 160),   # lf coxa
    2:  (40, 180),   # lf femur
    3:  (0, 150),    # lf tibia
    4:  (20, 145),   # rf coxa
    5:  (0, 140),    # rf femur
    6:  (30, 180),   # rf tibia
    7:  (20, 145),   # lr coxa
    8:  (0, 140),    # lr femur
    9:  (30, 180),   # lr tibia
    10: (35, 160),   # rr coxa
    11: (40, 180),   # rr femur
    12: (0, 150),    # rr tibia
}

# Limity symulatora: przestrzeń serwa, BEZ trimów, wpisane ręcznie.
# Femury: wspólny zakres logiczny 43.5-179.5 (jak na robocie po zwężeniu limitów).
# Odwrócone (5, 8) mają odbicie: 180 - 179.5 = 0.5, 180 - 43.5 = 136.5.
# Po zmianie trimu femurów przelicz je od nowa z MEASURED_LIMITS.
SIM_LIMITS = {
    1:  (35, 160),   # lf coxa
    2:  (43.5, 179.5),  # lf femur
    3:  (0, 150),    # lf tibia
    4:  (20, 145),   # rf coxa
    5:  (0.5, 136.5),  # rf femur (odwrócony)
    6:  (30, 180),   # rf tibia
    7:  (20, 145),   # lr coxa
    8:  (0.5, 136.5),  # lr femur (odwrócony)
    9:  (30, 180),   # lr tibia
    10: (35, 160),   # rr coxa
    11: (43.5, 179.5),  # rr femur
    12: (0, 150),    # rr tibia
}

###################################################### --- Geometria --- ####################################################################

# Punkty mocowania coxa w układzie robota (x, y, z) [mm].
# Używane do wizualizacji i geometrii skrętu (środek i promienie stóp).
LEG_ORIGINS = {
    "lf": (89, 69, 0),
    "rf": (89, -69, 0),
    "lr": (-89, 69, 0),
    "rr": (-89, -69, 0),
}

# Spód robota względem płaszczyzny osi coxa (z = 0) [mm], z modelu w Fusion 360: tym robot
# dotyka podłogi, gdy leży na brzuchu (płyta) albo mocno się przechyli (uchwyty coxa).
BODY_BOTTOM_SIZE = (164.0, 108.0)  # płyta pod korpusem: długość, szerokość
BODY_BOTTOM_BELOW_COXA = 26.0
COXA_BOTTOM_REACH = 54.0  # skraj spodu uchwytu, od osi coxa w stronę femura
COXA_BOTTOM_BELOW_COXA = 21.0
BODY_TOP_ABOVE_COXA = 17.5  # bez klatki nad elektroniką

# Obrót mocowania coxa od lokalnej osi +Y (na zewnątrz) w stronę +X.
# Przód: +45° do przodu; tył: -45° do tyłu, tak samo po obu stronach.
COXA_MOUNT_ANGLES = {
    "lf": 45.0,
    "rf": 45.0,
    "lr": -45.0,
    "rr": -45.0,
}




######################################################## --- Gaits --- ##################################################################

# Przesunięcia faz nóg dla chodu trot.
LEG_PHASE_OFFSET = {
    'lf': 0.0,
    'rf': 0.5,
    'lr': 0.5,
    'rr': 0.0,
}

# Wybór chodu i część cyklu spędzona z nogą w powietrzu.
# com_shift: automatyczne przesuwanie środka ciężkości nad podparcie
# (robot/com_planner.py). Wymaga chwili, gdy wszystkie nogi stoją na ziemi.
# mirror_backward: przy chodzie do tyłu fazy przednich i tylnych nóg zamieniają
# się miejscami, więc kolejność względem kierunku ruchu jest ta sama co do przodu
# (crawl do przodu: LR->LF->RR->RF, do tyłu: LF->LR->RF->RR).
# max_step_length: najdłuższy krok tego chodu [mm], także gdy step_length jest większe.
# max_servo_speed: gdy serwo musiałoby obrócić się szybciej [°/s], cykl na chwilę
# zwalnia. Tylko dla chodu, który w każdej chwili stoi stabilnie.
GAITS = {
    "trot": {"swing_ratio": 0.25, "com_shift": True, "max_step_length": 150.0,
             "phase_offsets": LEG_PHASE_OFFSET},
    "crawl": {
        "swing_ratio": 0.15,
        "com_shift": True,
        "mirror_backward": True,
        "max_servo_speed": 200.0,
        "phase_offsets": {"lf": 0.0, "lr": 0.25, "rf": 0.5, "rr": 0.75},
    },
}
# Kolejność nóg zmienia się dopiero, gdy |składowa przód/tył kierunku| przekroczy
# ten próg (histereza przy chodzie w bok). Zmiana w ruchu: wyhamowanie do zera.
BACKWARD_SWITCH = 0.3

# Planer CoM (gaity z "com_shift": True).
COM_MARGIN = 15.0  # docelowa odległość CoM od krawędzi trójkąta podparcia [mm]
COM_SHIFT_MAX = 50.0  # maksymalne automatyczne przesunięcie korpusu [mm]
# Crawl: korpus kołysze się płynnie przez cały cykl (gładka krzywa w obszarach
# stabilności). Trot: w oknie CoM podąża za linią podparcia, między oknami
# przejście profilem minimum-jerk.

DEFAULT_GAIT = "trot"
GAIT_CYCLE = ("trot", "crawl")




################################################## --- Komunikacja i pętla sterowania --- ####################################################

ESP = ("192.168.0.115", 8888)
LOOP_INTERVAL = 0.02  # odstęp między iteracjami pętli [s]

ACTIVE_SERVO_IDS = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12}

# Lokalny port blokady: tylko jeden program naraz wysyła komendy do ESP
# (main.py, symulator z włączonym przełącznikiem Robot, tools/). Zob. robot/link_lock.py.
LINK_LOCK_PORT = 8899

# Symulator, tryb Servos: maksymalna prędkość dojazdu serwa do suwaka [°/s].
# Działa tak samo w podglądzie i na robocie.
SERVO_PANEL_MAX_SPEED = 120.0




####################################################### --- Kontroler: osie i przyciski --- ####################################################

CONTROLLER_DEADZONE = 0.15
stick_deadzone = 0.0  # strefa martwa joysticka

LEFT_STICK_X_AXIS = 0
LEFT_STICK_Y_AXIS = 1
RIGHT_STICK_X_AXIS = 2
RIGHT_STICK_Y_AXIS = 3

GAIT_BUTTON = 0  # X / krzyżyk PS4; sprawdź indeks: python -m robot.joystick
REST_BUTTON = 1  # O / kółko PS4; sprawdź indeks: python -m robot.joystick
WALK_BUTTON = 2  # kwadrat PS4; sprawdź indeks: python -m robot.joystick
R1_BUTTON = 10  # indeks pygame na tym kontrolerze; w przeglądarce: przycisk 5

# D-pad jako przyciski (wariant zapasowy, gdy sterownik nie udostępnia hat).
DPAD_UP_BUTTON = 11
DPAD_DOWN_BUTTON = 12


