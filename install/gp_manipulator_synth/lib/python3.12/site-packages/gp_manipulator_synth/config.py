"""Global configuration parameters."""

CFG = {
    # Algorithm parameters
    "pop_size": 35,
    "generations": 40,
    "mutation_rate": 0.40,
    "crossover_rate": 0.75,
    "tournament_k": 3,
    "elitism": 2,
    
    # Escape from local minima
    "stagnation_limit": 6,
    "immigrant_ratio": 0.30,
    
    # System & Logging
    "seed": 0,
    "log_every": 5,
    
    # Physical constraints
    "min_links": 2,
    "max_links": 6,
    "min_len": 0.10,
    "max_len": 0.55,
    "max_total_length": 1.50,
    
    # Fitness weights
    "w_distance": 100.0,
    "w_length": 250.0,
    "w_links": 0.65,
    "w_collision": 5000.0,
    "w_motion": 0.5,
}