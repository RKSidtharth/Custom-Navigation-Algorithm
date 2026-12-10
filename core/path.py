"""Path reconstruction for parent chains."""


def reconstruct(parents, end):
    """Follow parents from an endpoint back to the root."""
    path = [end]
    while path[-1] in parents:
        path.append(parents[path[-1]])
    path.reverse()
    return path
