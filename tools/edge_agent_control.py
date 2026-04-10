import zmq
import sys

def main():
    # 1. Setup ZMQ Connection
    context = zmq.Context()
    socket = context.socket(zmq.REQ)
    
    # Optional: Add a timeout so the script doesn't hang forever if the C++ node is dead
    socket.setsockopt(zmq.RCVTIMEO, 2000) 
    socket.connect("tcp://127.0.0.1:5555")

    # 2. Send START command
    print("Sending START command to Edge Agent...")
    socket.send_string("START")
    try:
        reply = socket.recv_string()
        print(f"Agent replied: {reply} -> Recording STARTED.")
    except zmq.error.Again:
        print("Error: No response from Agent. Is the C++ node running?")
        sys.exit(1)

    # 3. Wait for user input
    print("\n" + "="*40)
    print("   RECORDING IN PROGRESS...")
    print("   Type 'q' and press Enter to STOP.")
    print("="*40 + "\n")

    while True:
        user_input = input("Command: ")
        if user_input.strip().lower() == 'q':
            break
        else:
            print("Invalid input. Type 'q' and press Enter to STOP.")

    # 4. Send STOP command
    print("\nSending STOP command to Edge Agent...")
    socket.send_string("STOP")
    try:
        reply = socket.recv_string()
        print(f"Agent replied: {reply} -> Recording STOPPED safely.")
    except zmq.error.Again:
        print("Error: Agent did not reply to STOP. Bag file might be corrupted.")

if __name__ == "__main__":
    main()
