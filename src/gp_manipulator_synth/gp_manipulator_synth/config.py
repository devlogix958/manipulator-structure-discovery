CFG = {
    # Algorithm parameters
    "pop_size": 150,
    "generations": 250,
    "mutation_rate": 0.5,
    "crossover_rate": 0.75,
    "tournament_k": 3,
    "elitism": 2,
    
    # Escape from local minima
    "stagnation_limit": 5,
    "immigrant_ratio": 0.30,
    
    # System & Logging
    "seed": 0,
    "log_every": 10,
    
    # Physical constraints
    "min_links": 2,
    "max_links": 10,
    "min_len": 0.10,
    "max_len": 0.60,
    "max_total_length": 1.60,
    
    # Fitness weights
    "w_distance": 100.0,
    "w_length": 250.0,
    "w_links": 0.2,
    "w_collision": 5000.0,
    "w_motion": 0.5,
}
