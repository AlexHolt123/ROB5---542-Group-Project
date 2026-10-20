# Verifies that the application entry point returns its expected initial state.
import unittest

from src.index import create_app


class CreateAppTests(unittest.TestCase):
    def test_create_app_returns_a_ready_application(self) -> None:
        self.assertEqual(
            create_app(),
            {
                "name": "ROB5---542-Group-Project",
                "status": "ready",
            },
        )


if __name__ == "__main__":
    unittest.main()
