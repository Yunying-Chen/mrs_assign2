import yaml
import networkx as nx

def load_task_graph(yaml_path):
    with open(yaml_path, 'r') as f:
        data = yaml.safe_load(f)

    G = nx.DiGraph()

    # Add tasks as nodes
    for task in data['tasks']:
        G.add_node(
            task['id'],
            type=task['type'],
            duration=task['duration'],
            location=tuple(task['location']),
            robots_required=task['robots_required'],
            formation=task.get('formation', None),
            layer=task.get('layer', None)
        )
        dependencies = task.get('dependency', [])
        if dependencies:
            for dep in dependencies:
                G.add_edge(dep, task['id'])

    return G

# G = load_task_graph("tasks.yml")
# print("Tasks:")
# for n, attr in G.nodes(data=True):
#     print(n, attr)

# print("\nPrecedence edges:")
# print(list(G.edges))

def load_robots(yaml_path):
    with open(yaml_path, "r") as f:
        data = yaml.safe_load(f)

    robots = {}
    for r in data["robots"]:
        robots[r["id"]] = {
            "pos": np.array(r["start_pos"]),
            "speed": r["speed"],
            "schedule": []
        }
    return robots
