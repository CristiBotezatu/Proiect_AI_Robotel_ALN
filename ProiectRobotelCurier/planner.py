import math
import random
import heapq
from simanneal import Annealer

# =================================================================
# 1. OPTIMIZARE TSP (Simulated Annealing)
# =================================================================
def distanta_euclidiana(p1, p2):
    return math.sqrt((p1[0] - p2[0])**2 + (p1[1] - p2[1])**2)

class TSPPlanner(Annealer):
    def __init__(self, stare_initiala, coordonate):
        self.coordonate = coordonate
        super().__init__(stare_initiala)

    def move(self):
        a, b = random.randint(0, len(self.state) - 1), random.randint(0, len(self.state) - 1)
        if a == 0 or b == 0: return
        self.state[a], self.state[b] = self.state[b], self.state[a]

    def energy(self):
        d = 0
        for i in range(len(self.state)):
            p1 = self.coordonate[self.state[i]]
            p2 = self.coordonate[self.state[(i + 1) % len(self.state)]]
            d += distanta_euclidiana(p1, p2)
        return d

# =================================================================
# 2. PLANIFICARE GLOBALĂ (A-Star / A*)
# =================================================================
DIMENSIUNE_HARTA = 14.0 # 14 metri (de la -7 la +7)
REZOLUTIE = 0.5
GRID_SIZE = int(DIMENSIUNE_HARTA / REZOLUTIE)

def coord_la_grid(x, y):
    grid_x = int((x + DIMENSIUNE_HARTA/2) / REZOLUTIE)
    grid_y = int((y + DIMENSIUNE_HARTA/2) / REZOLUTIE)
    return (max(0, min(GRID_SIZE - 1, grid_x)), max(0, min(GRID_SIZE - 1, grid_y)))

def grid_la_coord(grid_x, grid_y):
    x = (grid_x * REZOLUTIE) - (DIMENSIUNE_HARTA/2) + (REZOLUTIE/2)
    y = (grid_y * REZOLUTIE) - (DIMENSIUNE_HARTA/2) + (REZOLUTIE/2)
    return (x, y)

def adauga_perete_in_grid(harta, x_min, x_max, y_min, y_max):
    """Marchează zona unui zid cu 1 în matricea A*"""
    gx_min, gy_min = coord_la_grid(x_min, y_min)
    gx_max, gy_max = coord_la_grid(x_max, y_max)
    
    gx_start, gx_stop = min(gx_min, gx_max), max(gx_min, gx_max)
    gy_start, gy_stop = min(gy_min, gy_max), max(gy_min, gy_max)
    
    for i in range(gx_start, gx_stop + 1):
        for j in range(gy_start, gy_stop + 1):
            if 0 <= i < GRID_SIZE and 0 <= j < GRID_SIZE:
                harta[i][j] = 1

def euristica(a, b):
    return math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)

def a_star(harta_matrice, start_metri, goal_metri):
    start = coord_la_grid(start_metri[0], start_metri[1])
    goal = coord_la_grid(goal_metri[0], goal_metri[1])
    
    vecini = [(0,1), (0,-1), (1,0), (-1,0), (1,1), (1,-1), (-1,1), (-1,-1)]
    lista_inchisa = set()
    came_from = {}
    gscore = {start: 0}
    fscore = {start: euristica(start, goal)}
    lista_deschisa = []
    heapq.heappush(lista_deschisa, (fscore[start], start))

    while lista_deschisa:
        curent = heapq.heappop(lista_deschisa)[1]
        if curent == goal:
            drum_grid = []
            while curent in came_from:
                drum_grid.append(curent)
                curent = came_from[curent]
            drum_grid.reverse()
            drum_metri = [grid_la_coord(p[0], p[1]) for p in drum_grid]
            puncte_intermediare = drum_metri[::4] 
            puncte_intermediare.append(goal_metri)
            return puncte_intermediare

        lista_inchisa.add(curent)
        for i, j in vecini:
            vecin = (curent[0] + i, curent[1] + j)
            if 0 <= vecin[0] < GRID_SIZE and 0 <= vecin[1] < GRID_SIZE:
                if harta_matrice[vecin[0]][vecin[1]] == 1: continue
            else: continue
            if vecin in lista_inchisa: continue
                
            cost_pas = 1.414 if i != 0 and j != 0 else 1.0
            tentative_g = gscore[curent] + cost_pas
            if tentative_g < gscore.get(vecin, float('inf')):
                came_from[vecin] = curent
                gscore[vecin] = tentative_g
                fscore[vecin] = tentative_g + euristica(vecin, goal)
                heapq.heappush(lista_deschisa, (fscore[vecin], vecin))
                
    return [goal_metri]