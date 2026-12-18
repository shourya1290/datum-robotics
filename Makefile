.PHONY: up down test lint build

up:
	docker compose up --build

down:
	docker compose down

test:
	npm test

lint:
	npm run lint

build:
	npm run build
