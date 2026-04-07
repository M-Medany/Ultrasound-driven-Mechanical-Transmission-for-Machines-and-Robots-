import cv2 as cv2

def video_capture():
    capture = cv2.VideoCapture(2)

    # Get frame width and height for the video writer
    frame_width = int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))
    frame_height = int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = int(capture.get(cv2.CAP_PROP_FPS)) or 30  # Default to 30 if FPS not detected

    # Define the codec and create VideoWriter object
    fourcc = cv2.VideoWriter_fourcc(*'XVID')
    out = cv2.VideoWriter('test.avi', fourcc, fps, (frame_width, frame_height))

    while True:
        suc, frame = capture.read()
        if not suc:
            break

        # Write the frame to the output file
        out.write(frame)

        # Display the video feed
        cv2.imshow("Video", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    # Release resources
    capture.release()
    out.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    video_capture()