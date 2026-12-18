"""Reference autonomous match (entry point): ``python3 -m examples.reference_match.main --team yellow``.

Thin wrapper over ``autonomy.program``; needs NumPy and OpenCV (``pip install -r requirements.txt``).
"""
import sys

from autonomy.program import main

if __name__ == "__main__":
    sys.exit(main())
