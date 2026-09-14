import cv2
import numpy as np
import threading
import queue
import time

# Load the pre-trained Structured Forests model
model_path = 'model.yml.gz'  # Path to the compressed model file
try:
    edge_detector = cv2.ximgproc.createStructuredEdgeDetection(model_path)
except Exception as e:
    print(f"Error: Could not load the model. {e}")
    exit()

# Initialize video capture (webcam or video file)
cap = cv2.VideoCapture(0)  # Use 0 for webcam, or replace with video file path

if not cap.isOpened():
    print("Error: Could not open video source.")
    exit()

# Queues
frame_queue = queue.Queue(maxsize=10)
processed_queue = queue.Queue(maxsize=10)

running = True

# Initialize variables for temporal smoothing
previous_edges = None
alpha = 0.2  # Smoothing factor (0 < alpha < 1). Lower alpha means more smoothing.

# contrast enhancement using CLAHE
def enhance_contrast(frame):
    lab=cv2.cvtColor(frame, cv2.COLOR_BGR2LAB)
    l, a, b = cv2.split(lab)
    clahe=cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8,8))
    cl = clahe.apply(l)
    limg = cv2.merge((cl, a, b))
    enhanced=cv2.cvtColor(limg, cv2.COLOR_LAB2BGR)
    return enhanced

# gamma correction
def adjust_gamma(image, gamma=1.0):
    invGamma = 1.0/gamma
    table=np.array([((i/255)**invGamma)*255
                    for i in np.arange(0,256)]).astype("uint8")
    return cv2.LUT(image, table)

def capture_thread():
    while running:
        ret, frame = cap.read()
        if not ret:
            print("Error: Could not read frame.")
            break
        if not frame_queue.full():
            frame_queue.put(frame)
        time.sleep(0.01)

def processing_thread():
    global previous_edges
    while running:
        if not frame_queue.empty():
            frame = frame_queue.get()

            # Resize the frame for faster processing
            scale_percent = 30  # Reduce size to 30% (adjust as needed)
            width = int(frame.shape[1] * scale_percent / 100)
            height = int(frame.shape[0] * scale_percent / 100)
            frame_resized = cv2.resize(frame, (width, height))
            
            frame_resized = enhance_contrast(frame_resized)

            brightness = np.mean(frame_resized)
            gamma_val = 1.5 if brightness<80 else 1.0
            frame_resized=adjust_gamma(frame_resized, gamma_val)

            # Apply Gaussian blur (spatial smoothing) to reduce noise
            frame_blurred = cv2.GaussianBlur(frame_resized, (7, 7), 0)  # Increased kernel size for stronger smoothing

            # Normalize the frame to [0, 1] range
            frame_normalized = np.float32(frame_blurred) / 255.0

            # Detect edges using Structured Forests
            edges = edge_detector.detectEdges(frame_normalized)

            # adaptive thresholding based on edge intensity
            mean_val = np.mean(edges)
            threshold_val = max(0.1, min(0.3, mean_val*1.2))         # clamp b/w 0.1 and 0.3
            _, binary_edges = cv2.threshold(edges, threshold_val, 255, cv2.THRESH_BINARY)
            binary_edges=np.uint8(binary_edges)

            # Apply morphological operations to clean up the edge map
            kernel = np.ones((5, 5), np.uint8)
            cleaned_edges = cv2.morphologyEx(binary_edges, cv2.MORPH_CLOSE, kernel)  # Close small gaps
            cleaned_edges = cv2.morphologyEx(cleaned_edges, cv2.MORPH_OPEN, kernel)  # Remove small noise

            # Temporal smoothing (exponential moving average)
            if previous_edges is not None:
                smoothed_edges = cv2.addWeighted(cleaned_edges, alpha, previous_edges, 1 - alpha, 0)
            else:
                smoothed_edges = cleaned_edges

            # Update the previous edges for the next iteration
            previous_edges = smoothed_edges

            # Send to display
            if not processed_queue.full():
                processed_queue.put((frame_resized, smoothed_edges))

        else:
            time.sleep(0.01)

def display_thread():
    while running:
        if not processed_queue.empty():
            frame_resized, smoothed_edges = processed_queue.get()
            # Display the results
            cv2.imshow("Original Frame", frame_resized)
            cv2.imshow("Smoothed Edges", smoothed_edges)
            
            # Exit on 'q' key press
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

        else:
            time.sleep(0.01)

# Create and start threads
t1 = threading.Thread(target=capture_thread)
t2 = threading.Thread(target=processing_thread)
t3 = threading.Thread(target=display_thread)

t1.start()
t2.start()
t3.start()

try:
    while t3.is_alive():
        time.sleep(0.1)
except KeyboardInterrupt:
    print("Interrupted by user")

# Stop everything
running=False
t1.join()
t2.join()
t3.join()
cap.release()
cv2.destroyAllWindows()

