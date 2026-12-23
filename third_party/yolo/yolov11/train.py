import argparse
from ultralytics import YOLO

def main(opt):
    # Load the YOLO model from pre-trained weights
    print(f"Loading model from {opt.weights}")
    model = YOLO(opt.weights)

    # Start training
    print("Starting training...")
    model.train(
        data=opt.data,         # Path to the dataset config file (data.yaml)
        imgsz=opt.img,         # Image input size
        batch=opt.batch,       # Batch size
        epochs=opt.epochs,     # Number of training epochs
        workers=1              # Set to 1 for low-resource devices like Raspberry Pi
    )
    print("Training completed.")

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument('--img', type=int, default=640, help='Input image size')
    parser.add_argument('--batch', type=int, default=64, help='Batch size')
    parser.add_argument('--epochs', type=int, default=300, help='Number of training epochs')
    parser.add_argument('--data', type=str, default='data.yaml', help='Path to data.yaml file')
    parser.add_argument('--weights', type=str, default='yolo11n.pt', help='Path to pre-trained weights')

    opt = parser.parse_args()
    main(opt)
