import random
import numpy as np

AVAILABLE_AXES = ("X", "Y", "Z")

def create_random_gene(cfg):
    axis = random.choice(AVAILABLE_AXES)
    length = round(random.uniform(cfg["min_len"], cfg["max_len"]), 4)
    return (axis, length)

def create_random_genes(cfg):
    num_links = random.randint(cfg["min_links"], cfg["max_links"])
    return [create_random_gene(cfg) for _ in range(num_links)]

def enforce_size_limits(genes, cfg):
    genes = genes[:cfg["max_links"]]
    while len(genes) < cfg["min_links"]:
        genes.append(create_random_gene(cfg))
    return genes


def apply_mutation(genes, cfg, sigma=0.08):
    mutated_genes = list(genes)

    possible_mutations = ["length", "axis"]

    if len(mutated_genes) < cfg["max_links"]:
        possible_mutations.append("add")

    if len(mutated_genes) > cfg["min_links"]:
        possible_mutations.append("delete")

    mutation_type = random.choice(possible_mutations)

    if mutation_type == "add":
        insert_idx = random.randint(0, len(mutated_genes))
        mutated_genes.insert(insert_idx, create_random_gene(cfg))

    elif mutation_type == "delete":
        delete_idx = random.randrange(len(mutated_genes))
        mutated_genes.pop(delete_idx)

    elif mutation_type == "length":
        i = random.randrange(len(mutated_genes))
        axis, length = mutated_genes[i]
        new_length = length + random.gauss(0, sigma)
        clamped_length = round(
            min(cfg["max_len"], max(cfg["min_len"], new_length)), 4
        )
        mutated_genes[i] = (axis, clamped_length)

    elif mutation_type == "axis":
        i = random.randrange(len(mutated_genes))
        axis, length = mutated_genes[i]
        new_axis = random.choice([a for a in AVAILABLE_AXES if a != axis])
        mutated_genes[i] = (new_axis, length)

    return mutated_genes

def perform_crossover(genome_a, genome_b, cfg):
    cut_a = random.randint(1, len(genome_a) - 1)
    cut_b = random.randint(1, len(genome_b) - 1)
    
    child1 = enforce_size_limits(genome_a[:cut_a] + genome_b[cut_b:], cfg)
    child2 = enforce_size_limits(genome_b[:cut_b] + genome_a[cut_a:], cfg)
    return [child1, child2]

def tournament_selection(population, cfg):
    contenders = random.sample(population, cfg["tournament_k"])
    best_contender = min(contenders, key=lambda ind: ind["fitness"])
    return best_contender["genes"]

def create_individual(genes, evaluate_fn):
    return {"genes": genes, **evaluate_fn(genes)}

def describe_individual(ind):
    chain_str = " -> ".join(f"[{a}:{l:.2f}]" for a, l in ind["genes"])
    return (f"fit={ind['fitness']:.1f} err={ind['error'] * 1000:.1f}mm "f"collisions={ind['collisions']} links={len(ind['genes'])}: {chain_str}")

def shake_population(population, best_individual, cfg, evaluate_fn):

    new_population = [best_individual]
    
    num_immigrants = int(cfg["pop_size"] * cfg["immigrant_ratio"])
    for _ in range(num_immigrants):
        new_population.append(create_individual(create_random_genes(cfg), evaluate_fn))
        
    idx = 0
    while len(new_population) < cfg["pop_size"]:
        genes = population[idx % len(population)]["genes"]
        for _ in range(random.randint(2, 3)):
            genes = apply_mutation(genes, cfg, sigma=0.22)
        new_population.append(create_individual(genes, evaluate_fn))
        idx += 1
        
    return sorted(new_population, key=lambda ind: ind["fitness"])

def execute_gp(evaluate_fn, cfg, log_fn=print):
  
    random.seed(cfg["seed"])
    np.random.seed(cfg["seed"])
    history = {"best_fitness": [], "mean_fitness": [], "best_error_mm": [], "shakes": []}
    
    # Initialize population
    population = sorted([create_individual(create_random_genes(cfg), evaluate_fn) for _ in range(cfg["pop_size"])],key=lambda ind: ind["fitness"])
    
    best_overall = population[0]
    stagnation_count = 0
    
    for gen in range(1, cfg["generations"] + 1):
        # Elitism: keep best individuals
        new_population = population[:cfg["elitism"]]
        
        while len(new_population) < cfg["pop_size"]:
            parent1 = tournament_selection(population, cfg)
            parent2 = tournament_selection(population, cfg)
            
            if random.random() < cfg["crossover_rate"]:
                children = perform_crossover(parent1, parent2, cfg)
            else:
                children = [parent1, parent2]
                
            for genes in children:
                if random.random() < cfg["mutation_rate"]:
                    genes = apply_mutation(genes, cfg)
                if len(new_population) < cfg["pop_size"]:
                    new_population.append(create_individual(genes, evaluate_fn))
                    
        population = sorted(new_population, key=lambda ind: ind["fitness"])
        
        # Check for stagnation
        if population[0]["fitness"] < best_overall["fitness"] - 1e-3:
            best_overall = population[0]
            stagnation_count = 0
        else:
            stagnation_count += 1
            
   
        history["best_fitness"].append(best_overall["fitness"])
        history["mean_fitness"].append(float(np.mean([ind["fitness"] for ind in population])))
        history["best_error_mm"].append(best_overall["error"] * 1000)
        
        if gen == 1 or gen % cfg["log_every"] == 0:
            log_fn(f"gen {gen:3d}/{cfg['generations']} | {describe_individual(best_overall)}")
            
     
        if stagnation_count >= cfg["stagnation_limit"] and gen < cfg["generations"]:
            log_fn(">>> population shake (local minimum detected)")
            population = shake_population(population, best_overall, cfg, evaluate_fn)
            history["shakes"].append(gen)
            stagnation_count = 0
            if population[0]["fitness"] < best_overall["fitness"]:
                best_overall = population[0]
                
    return best_overall, history


def run_gp(evaluate_fn, cfg, log=print):
    return execute_gp(evaluate_fn, cfg, log_fn=log)

describe = describe_individual