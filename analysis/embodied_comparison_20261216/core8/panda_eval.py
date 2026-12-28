"""Use the archived, verified physical evaluator with the pre-registered case order."""
import evaluate

evaluate.FORMAL_CASES.extend(
    (suite, 0, index)
    for suite in ("libero_spatial", "libero_object")
    for index in (2, 3, 4)
)


if __name__ == "__main__":
    raise SystemExit(evaluate.main())
