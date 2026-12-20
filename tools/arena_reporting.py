"""Stop-reason selection for deterministic offline frontier runs."""


def frontier_stop_reason(frontier_found, iterations_completed, iteration_limit=300):
    if not frontier_found:
        return 'no reachable non-blacklisted frontier'
    if iterations_completed == iteration_limit:
        return 'iteration limit'
    return None
