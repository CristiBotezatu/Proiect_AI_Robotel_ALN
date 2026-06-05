import time
import math
import random

V_BASE = 1.5
V_MAX = 5.0
K_SENSOR = 8.0
WEIGHTS = [(+0.5, -0.5), (+1.0, -1.0), (+1.5, -1.5), (+2.0, -2.0),
           (-2.0, +2.0), (-1.5, +1.5), (-1.0, +1.0), (-0.5, +0.5)]

def verifica_obstacole(sim, senzori):
    obstacol = False
    cs, cd = 0.0, 0.0
    dist_p = 1.0
    for i, (w_l, w_r) in enumerate(WEIGHTS):
        res, dist, *_ = sim.readProximitySensor(senzori[i])
        if res and dist < 0.5:
            obstacol = True
            prox = 1.0 - (dist / 0.5)
            cs += K_SENSOR * w_l * prox
            cd += K_SENSOR * w_r * prox
            if dist < dist_p: dist_p = dist
    return obstacol, cs, cd, dist_p

def mergi_la_punct(sim, robot, l_mot, r_mot, senzori, nume, tx, ty, istoric_x, istoric_y):
    print(f"\n---> TINTA: {nume} [X={tx:.2f}, Y={ty:.2f}]")
    stare = "NAVIGARE"
    timp_rec = 0
   
    while True:
        try:
            pos = sim.getObjectPosition(robot, sim.handle_world)
            orient = sim.getObjectOrientation(robot, sim.handle_world)
            cx, cy, unghi = pos[0], pos[1], orient[2]
           
            # Salvăm datele pentru graficul final
            istoric_x.append(cx)
            istoric_y.append(cy)
           
            dist_t = math.sqrt((tx - cx)**2 + (ty - cy)**2)
            if dist_t < 0.25:
                print(f"*** Am ajuns la {nume}! ***")
                sim.setJointTargetVelocity(l_mot, 0.0)
                sim.setJointTargetVelocity(r_mot, 0.0)
                # Dacă e doar un pas intermediar, face pauză mică
                if "Waypoint" in nume:
                    time.sleep(0.2)
                else:
                    time.sleep(2.0)
                break
               
            err_u = math.atan2(math.sin(math.atan2(ty - cy, tx - cx) - unghi),
                               math.cos(math.atan2(ty - cy, tx - cx) - unghi))
            obst, cs, cd, dp = verifica_obstacole(sim, senzori)
           
            if stare == "RECUPERARE_SPATE":
                v_s, v_d = -2.5, -2.5
                timp_rec -= 1
                if timp_rec <= 0:
                    stare = "RECUPERARE_ROTIRE"
                    timp_rec = 12
            elif stare == "RECUPERARE_ROTIRE":
                if not hasattr(mergi_la_punct, "dir_rnd"): mergi_la_punct.dir_rnd = random.choice([-1, 1])
                v_s, v_d = -2.5 * mergi_la_punct.dir_rnd, 2.5 * mergi_la_punct.dir_rnd
                timp_rec -= 1
                if timp_rec <= 0:
                    stare = "RECUPERARE_INAINTE"
                    timp_rec = 20
                    del mergi_la_punct.dir_rnd
            elif stare == "RECUPERARE_INAINTE":
                v_s, v_d = V_BASE, V_BASE
                timp_rec -= 1
                if timp_rec <= 0: stare = "NAVIGARE"
            else:
                if dp < 0.25: 
                    stare = "RECUPERARE_SPATE"
                    timp_rec = 15
                    v_s, v_d = -2.5, -2.5
                else:
                    if obst: 
                        v_s, v_d = V_BASE + cs, V_BASE + cd
                    elif abs(err_u) > 0.2: 
                        v_s, v_d = (-1.5, 1.5) if err_u > 0 else (1.5, -1.5)
                    else: 
                        v_s, v_d = V_BASE, V_BASE
           
            sim.setJointTargetVelocity(l_mot, max(-5.0, min(5.0, v_s)))
            sim.setJointTargetVelocity(r_mot, max(-5.0, min(5.0, v_d)))
            time.sleep(0.05)
        except Exception: 
            exit(0)