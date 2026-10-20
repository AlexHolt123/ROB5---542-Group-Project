# Provides the small application state used by the repository smoke test.


def create_app() -> dict[str, str]:
    """Create the initial application state."""
    return {
        "name": "ROB5---542-Group-Project",
        "status": "ready",
    }


if __name__ == "__main__":
    print("ROB5---542-Group-Project is ready.")
