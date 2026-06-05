import random
import matplotlib.pyplot as plt
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# Importăm inteligența din celelalte 2 fișiere ale tale
from planner import TSPPlanner, a_star, adauga_perete_in_grid, GRID_SIZE
from controller import mergi_la_punct

istoric_x = []
istoric_y = []

def genereaza_harta_finala(puncte, ist_x, ist_y):
    print("\nGenerăm raportul vizual al misiunii...")
    plt.figure(figsize=(10, 7))
    plt.plot(ist_x, ist_y, label='Traiectorie Robot (XY)', color='blue', linewidth=2)
    for nume, coord in puncte.items():
        plt.scatter(coord[0], coord[1], s=100, zorder=5)
        plt.text(coord[0]+0.1, coord[1]+0.1, nume, fontsize=12, fontweight='bold')
    plt.title("Harta de Livrare: Optimizare TSP + A* + Navigație Reactivă")
    plt.xlabel("X (metri)")
    plt.ylabel("Y (metri)")
    plt.grid(True, linestyle='--', alpha=0.7)
    plt.legend()
    plt.savefig("traiectorie_robot.png")
    plt.show()

if __name__ == '__main__':
    random.seed(42)
    
    # 1. Harta virtuală pentru A*
    harta_grila = [[0 for _ in range(GRID_SIZE)] for _ in range(GRID_SIZE)]

    # --- AICI ADAUGI ZIDURILE TALE ---
    # Uite zidul pe care l-ai calculat tu adineauri, gata adăugat cu marja de eroare:
    adauga_perete_in_grid(harta_grila, 2.200, 2.800, 1.500, 4.500)
    adauga_perete_in_grid(harta_grila, 4.800, 5.700, 0.000, 6.000)
    # 1. Peretele de SUS (Ex: de la X=-3 la X=7, și Y gros undeva sus la Y=6)
    adauga_perete_in_grid(harta_grila, -3.000, 7.000, 5.800, 6.500)
    
    # 2. Peretele de JOS (Ex: sub Bază și Punct_A, undeva la Y=-1.5 sau -2.0)
    adauga_perete_in_grid(harta_grila, -3.000, 7.000, -2.500, -1.800)
    
    # 3. Peretele din STÂNGA (Ex: în stânga Bazei, undeva la X=-2.5)
    adauga_perete_in_grid(harta_grila, -3.000, -2.200, -2.500, 6.500)
    
    # 4. Peretele din DREAPTA (Ex: în dreapta Punctului B, undeva la X=6.5)
    adauga_perete_in_grid(harta_grila, 6.200, 7.000, -2.500, 6.500)
    puncte_livrare = {"Baza": (-1.5, 1.5), "Punct_A": (1.0, 0.0), "Punct_B": (5.0, 0.5), "Punct_C": (4.0, 5.0)}
   
    # 2. Planificare TSP
    print("Calculăm ruta optimă (TSP)...")
    solver = TSPPlanner(list(puncte_livrare.keys()), puncte_livrare)
    solver.steps = 10000
    ruta, _ = solver.anneal()
   
    # 3. Conectare CoppeliaSim
    client = RemoteAPIClient()
    sim = client.require('sim')
    robot = sim.getObject('/PioneerP3DX')
    l_m = sim.getObject('/PioneerP3DX/leftMotor')
    r_m = sim.getObject('/PioneerP3DX/rightMotor')
    senz = [sim.getObject(f'/PioneerP3DX/ultrasonicSensor[{i}]') for i in range(8)]
   
    try:
        punct_curent = "Baza"
        for p in ruta:
            if p == "Baza": continue
            
            # A* calculează pașii ocolind zidurile
            start_coord = puncte_livrare[punct_curent]
            scop_coord = puncte_livrare[p]
            drum_sigur = a_star(harta_grila, start_coord, scop_coord)
            
            for index, waypoint in enumerate(drum_sigur):
                nume_temp = p if index == len(drum_sigur)-1 else f"Waypoint_{index+1} spre {p}"
                mergi_la_punct(sim, robot, l_m, r_m, senz, nume_temp, waypoint[0], waypoint[1], istoric_x, istoric_y)
                
            punct_curent = p
            
        # A* înapoi la Bază
        drum_spre_baza = a_star(harta_grila, puncte_livrare[punct_curent], puncte_livrare["Baza"])
        for index, waypoint in enumerate(drum_spre_baza):
            nume_temp = "Baza_Final" if index == len(drum_spre_baza)-1 else f"Waypoint_Baza_{index+1}"
            mergi_la_punct(sim, robot, l_m, r_m, senz, nume_temp, waypoint[0], waypoint[1], istoric_x, istoric_y)
            
        print("\nMISIUNE REUȘITĂ!")
        genereaza_harta_finala(puncte_livrare, istoric_x, istoric_y)
        
    except KeyboardInterrupt: 
        pass
    finally:
        sim.setJointTargetVelocity(l_m, 0.0)
        sim.setJointTargetVelocity(r_m, 0.0)