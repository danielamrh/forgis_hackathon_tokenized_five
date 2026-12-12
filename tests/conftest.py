# Import numpy once, before any test starts background threads (mock cameras use cv2/numpy). Otherwise
# pytest.approx may import numpy at the same moment as such a thread: "partially initialized module 'numpy'".
import numpy  # noqa: F401
