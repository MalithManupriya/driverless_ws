#!/usr/bin/env python3

from ultralytics import YOLO
import yaml
import os

def train_model():
    # Model configuration
    config = {
        'path': 'datasets/cones',
        'train': 'images/train',
        'val': 'images/val',
        'nc': 2,  # number of classes
        'names': ['blue_cone', 'yellow_cone']
    }
    
    # Save config file
    with open('cone_dataset.yaml', 'w') as f:
        yaml.dump(config, f)
    
    # Load model
    model = YOLO('yolov8s.pt')  # Start from pre-trained small model
    
    # Training parameters
    training_params = {
        'data': 'cone_dataset.yaml',
        'epochs': 100,
        'imgsz': 640,
        'batch': 16,
        'patience': 10,
        'save': True,
        'device': 0,  # GPU
        'workers': 4,
        'optimizer': 'AdamW',
        'lr0': 0.001,
        'weight_decay': 0.0005,
        'augment': True,
        'mosaic': 0.5,
        'mixup': 0.1,
    }
    
    # Start training
    results = model.train(**training_params)
    
    # Validate model
    metrics = model.val()
    print(f"mAP@0.5: {metrics.box.map50:.4f}")
    print(f"mAP@0.5:0.95: {metrics.box.map:.4f}")
    print(f"Precision: {metrics.box.p:.4f}")
    print(f"Recall: {metrics.box.r:.4f}")
    
    return model

if __name__ == '__main__':
    train_model()