import argparse
from ultralytics import YOLO

def run_export(args):
    # 1. Load model (.pt file)
    print(f"Loading PyTorch model from: {args.weights}")
    model = YOLO(args.weights)

    # 2. Export model
    # format corresponds to command line argument --include
    # half corresponds to command line argument --half
    # device corresponds to command line argument --device
    # imgsz corresponds to command line argument --imgsz (default is [480, 640])
    
    print(f"Exporting to {args.include} engine...")
    print(f"Configuration: Device={args.device}, Half={args.half}, Imgsz={args.imgsz}")

    try:
        model.export(
            format=args.include,
            imgsz=args.imgsz,
            half=args.half,
            device=args.device
        )
        print(f"Export finished! The .{args.include} file has been created.")
    except Exception as e:
        print(f"Export failed: {e}")

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description='Export YOLO26 model to TensorRT/ONNX etc.')

    # Required argument: weight file path
    # required=True means this argument must be provided, otherwise an error will occur. 
    # If you want to set a default value, remove required=True and add default='best.pt'
    parser.add_argument('--weights', type=str, required=True, help='Path to the .pt model file')

    # Optional argument: export format (default is engine)
    parser.add_argument('--include', type=str, default='openvino', help='Export format (openvino,engine, onnx, etc.)')

    # Optional argument: device (default is 0)
    parser.add_argument('--device', default='cpu', help='Cuda device, i.e. 0 or 0,1,2,3 or cpu')

    # Optional argument: half precision (default is False, becomes True when --half is specified)
    # action='store_true' means if --half is present in command line, this variable becomes True, otherwise False
    parser.add_argument('--half', action='store_true', help='Use FP16 half-precision')

    # Optional argument: image size (default is 480 640)
    # nargs='+' allows multiple numbers to be passed, e.g., --imgsz 640 640
    parser.add_argument('--imgsz', nargs='+', type=int, default=[640,640], help='Image size (h, w)')

    args = parser.parse_args()
    
    # Run export function
    run_export(args)