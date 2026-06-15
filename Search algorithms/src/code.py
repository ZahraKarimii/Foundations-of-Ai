from environment import Map
from collections import deque
import heapq
import math

def bfs(env):

    start = env.get_start_state()
    if env.is_goal_state(start):
        yield ("goal", [start])
        return

    frontier = deque([start])
    came_from = {start: None}

    while frontier:
        current_state = frontier.popleft()
        yield ("expand", current_state)

        if env.is_goal_state(current_state):
            path = []
            curr = current_state
            while curr is not None:
                path.append(curr)
                curr = came_from[curr]
            path.reverse()
            yield ("goal", path)
            return

        for neighbor, cost in env.get_successors(current_state):
            if neighbor not in came_from:
                came_from[neighbor] = current_state
                yield ("frontier", neighbor)
                frontier.append(neighbor)
                
    yield ("fail", None)

def dls(env):

    start = env.get_start_state()
    max_depth = 150 
    
    for limit in range(1, max_depth):
        yield ("reset_visuals", None)
        
        frontier = [(start, [start])]
        depth_reached = {start: 0}
        
        while frontier:
            current_state, path = frontier.pop()
            yield ("expand", current_state)
            
            if env.is_goal_state(current_state):
                yield ("goal", path)
                return
                
            current_depth = len(path) - 1
            if current_depth < limit:
                for neighbor, cost in env.get_successors(current_state):

                    if neighbor not in depth_reached or current_depth + 1 < depth_reached[neighbor]:
                        depth_reached[neighbor] = current_depth + 1
                        yield ("frontier", neighbor)
                        frontier.append((neighbor, path + [neighbor]))
                        
    yield ("fail", None)

def bds(env):

    goal_state = env.get_goal_state()
    start = env.get_start_state()
    
    if start == goal_state:
        yield ("goal", [start])
        return
        
    frontier_fwd = deque([start])
    frontier_bwd = deque([goal_state])
    
    came_from_fwd = {start: None}
    came_from_bwd = {goal_state: None}
    
    while frontier_fwd and frontier_bwd:

        current_fwd = frontier_fwd.popleft()
        yield ("expand", current_fwd)
        
        if current_fwd in came_from_bwd:
            yield ("goal", reconstruct_bds_path(came_from_fwd, came_from_bwd, current_fwd))
            return
            
        for neighbor, cost in env.get_successors(current_fwd):
            if neighbor not in came_from_fwd:
                came_from_fwd[neighbor] = current_fwd
                yield ("frontier", neighbor)
                frontier_fwd.append(neighbor)
                
        current_bwd = frontier_bwd.popleft()
        yield ("expand", current_bwd)
        
        if current_bwd in came_from_fwd:
            yield ("goal", reconstruct_bds_path(came_from_fwd, came_from_bwd, current_bwd))
            return
            
        for neighbor, cost in env.get_predecessors(current_bwd):
            if neighbor not in came_from_bwd:
                came_from_bwd[neighbor] = current_bwd
                yield ("frontier", neighbor)
                frontier_bwd.append(neighbor)
                
    yield ("fail", None)

def reconstruct_bds_path(came_from_fwd, came_from_bwd, intersect):
    path_fwd = []
    curr = intersect
    while curr is not None:
        path_fwd.append(curr)
        curr = came_from_fwd[curr]
    path_fwd.reverse()
    
    path_bwd = []
    curr = came_from_bwd[intersect]
    while curr is not None:
        path_bwd.append(curr)
        curr = came_from_bwd[curr]
        
    return path_fwd + path_bwd[1:]

def astar(env):

    goal_state = env.get_goal_state()
    start = env.get_start_state()

    def heuristic(state):
        return math.hypot(state[0] - goal_state[0], state[1] - goal_state[1])

    def heuristic_bonus(state):
        return heuristic(state) * 3.0

    pq = []
    heapq.heappush(pq, (heuristic(start), 0, start, [start]))
    #heapq.heappush(pq, (heuristic_bonus(start), 0, start, [start]))

    
    visited = {}

    while pq:
        f, g, current, path = heapq.heappop(pq)

        if current in visited and visited[current] <= g:
            continue
        visited[current] = g

        yield ("expand", current)

        if env.is_goal_state(current):
            yield ("goal", path)
            return

        for neighbor, cost in env.get_successors(current):
            new_g = g + cost
            if neighbor not in visited or new_g < visited.get(neighbor, float('inf')):
                new_f = new_g + heuristic(neighbor)
                #new_f = new_g + heuristic_bonus(neighbor)
                heapq.heappush(pq, (new_f, new_g, neighbor, path + [neighbor]))
                yield ("frontier", neighbor)

    yield ("fail", None)


if __name__ == "__main__":
    map = Map(
        search_algorithm=bds,
        seed=42,
        delay=5
    )
    map.start()